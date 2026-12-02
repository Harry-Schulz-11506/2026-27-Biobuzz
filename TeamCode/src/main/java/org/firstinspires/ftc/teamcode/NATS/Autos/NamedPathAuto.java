package org.firstinspires.ftc.teamcode.NATS.Autos;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.NATS.AutoActions;
import org.firstinspires.ftc.teamcode.NATS.PoseStorage;
import org.firstinspires.ftc.teamcode.NATS.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * An auto built from a list of NAMED paths (made in the Pedro visualizer).
 * The NAME of each path says what the robot does on it:
 *
 *   (0.7)               at the END of the name = max path speed, 0 to 1. No number = full speed.
 *   "intake"            intake motors run (swapped direction) (pivot down) the whole path, off + pivot up at the end
 *   "flower down"       flower goes down as the path starts
 *   "flower up"         flower goes up as the path starts
 *   "shoot at start"    shoot BEFORE driving the path
 *   "shoot at end"      shoot AFTER driving the path (also matches "and shoot at end")
 *   "home turret" or "turret homed"   turret back to 0 deg after the path
 *   anything else ("Drive", "Drive Only") just drives
 *
 * Words can be combined: "Shoot at start and intake while moving (0.7)".
 * Shots track RED cell 2 below SHOT_CELL1_MIN_Y inches, RED cell 1 above it.
 */
public abstract class NamedPathAuto extends LinearOpMode {

    /** Shots from the field at or above this Y track CELL 1 (top goal), below it CELL 2. */
    public static double SHOT_CELL1_MIN_Y = 60;
    public static long TURRET_HOME_MS = 600;
    /** If the robot moves less than STALL_MIN_MOVE_IN for STALL_MS, give up on the path and go to the next one. */
    public static long STALL_MS = 1000;
    /**
     * Added to EVERY heading (the start pose and every path) so the robot faces the other way round.
     * The path files were drawn with the robot's front pointing along the 180 deg headings; 180 here turns the
     * robot half a turn so its front leads instead of its back. Set 0 for the path file headings as drawn.
     */
    public static double HEADING_OFFSET_DEG = 180;
    /** A line can never be shorter than this (Pedro cannot follow a 0 length line). */
    public static double MIN_LINE_IN = 1.5;
    /**
     * true  = the (0.7) / (0.5) in a path name caps that path's speed (maxPathSpeed).
     * false = every path runs at full speed. OneTipBlue only caps ONE path; this auto capped most of them,
     *         which can make the follower stutter. Turn it on again once the driving is smooth.
     */
    public static boolean APPLY_PATH_SPEED = false;
    /** Before a shot the robot must have moved less than SETTLE_MOVE_IN over SETTLE_MS (or the ready timeout runs out). */
    public static long SETTLE_MS = 200;
    public static double SETTLE_MOVE_IN = 0.3;
    /**
     * true  = this loop calls follower.update() AND Ivy's follow() may call it too (twice per loop, as OneTipBlue does).
     * false = only Ivy's follow() updates the follower while driving (untested here: it broke the pathing);
     *         if the robot then does not move at all, set it back to true.
     */
    public static boolean UPDATE_FOLLOWER_IN_LOOP = true;
    public static double STALL_MIN_MOVE_IN = 0.5;

    protected final PoseFactory poseFactory = PoseFactory.degrees();

    protected Follower follower;
    protected AutoActions mech;
    private int shotsStarted = 0;

    /** One path: where it ends, how the heading goes, and the name that says what to do. */
    protected static class Step {
        final String name;
        final double x, y;
        double startDeg = 180, endDeg = 180;
        boolean tangentReverse = false;
        boolean tangentForward = false;
        final List<double[]> via = new ArrayList<>(); // bezier control points, in order (1 or 2)
        double backIn = 0;
        double shortenIn = 0;
        long holdMs = 0;

        Step(String name, double x, double y) { this.name = name; this.x = x; this.y = y; }

        /** Linear heading from startDeg to endDeg. */
        Step heading(double startDeg, double endDeg) { this.startDeg = startDeg; this.endDeg = endDeg; return this; }
        /** Face along the direction of travel (tangential, forward). */
        Step tangent() { this.tangentForward = true; return this; }
        /** Face away from the direction of travel (tangential, reversed). */
        Step tangentReverse() { this.tangentReverse = true; return this; }
        /** Move the end point this many inches directly AWAY from the goal it shoots at (shoot from farther back). */
        Step back(double inches) { this.backIn = inches; return this; }
        /** Make this line shorter: pull its end point back toward where it starts by this many inches. */
        Step shorten(double inches) { this.shortenIn = inches; return this; }
        /** Wait this long at the END of the line (intake keeps running while it waits). */
        Step hold(long ms) { this.holdMs = ms; return this; }
        /** Add a bezier control point (call twice for 2 control points). */
        Step via(double cx, double cy) { this.via.add(new double[]{cx, cy}); return this; }
    }

    protected abstract double startX();
    protected abstract double startY();
    protected abstract double startHeadingDeg();
    protected abstract List<Step> steps();

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(poseFactory.of(startX(), startY(), normDeg(startHeadingDeg() + HEADING_OFFSET_DEG)));
        follower.update();
        mech = new AutoActions(hardwareMap, follower);
        mech.aimStraightAhead(); // turret stays at its zero during INIT

        List<Step> steps = steps();
        telemetry.addData("Auto", getClass().getSimpleName());
        for (int i = 0; i < steps.size(); i++) telemetry.addLine((i + 1) + ". " + steps.get(i).name);
        telemetry.addLine("Turret straight ahead until START.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) { mech.stopAll(); return; }

        try {
            Command route = buildRoute(steps);
            schedule(route);
            while (opModeIsActive() && Scheduler.isScheduled(route)) {
                if (UPDATE_FOLLOWER_IN_LOOP) follower.update();
                Scheduler.execute();
                mech.update();
                savePose();
                mech.addTelemetry(telemetry);
                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
                telemetry.update();
            }
            mech.stopAll();
            // Hold the end pose until the auto ends, keeping the saved pose current for TeleOp.
            while (opModeIsActive()) { follower.update(); mech.update(); savePose(); }
        } finally {
            savePose(); // also runs when STOP is pressed early
        }
    }

    /** Remember where the robot is so TeleOp can start from it (RobotConfig.USE_AUTO_END_POSE). */
    private void savePose() {
        if (follower != null) PoseStorage.lastPose = follower.pose();
    }

    // ===================== NAME -> COMMANDS =====================

    private Command buildRoute(List<Step> steps) {
        List<Command> all = new ArrayList<>();
        double px = startX(), py = startY();
        for (Step s : steps) {
            String n = s.name.toLowerCase(Locale.ROOT);
            boolean shootStart = n.contains("shoot at start");
            boolean shootEnd = n.contains("shoot at end");
            boolean intake = n.contains("intake");
            boolean flowerDown = n.contains("flower down");
            boolean flowerUp = n.contains("flower up");
            boolean homeTurret = n.contains("home turret") || n.contains("turret homed");
            double speed = speedOf(s.name);

            double a = s.tangentForward ? tangentDeg(px, py, s.x, s.y) : (s.tangentReverse ? tangentReverseDeg(px, py, s.x, s.y) : s.startDeg);
            double b = (s.tangentForward || s.tangentReverse) ? a : s.endDeg;
            a = normDeg(a + HEADING_OFFSET_DEG);
            b = normDeg(b + HEADING_OFFSET_DEG);
            Pose from = poseFactory.of(px, py, a);
            double ex = s.x, ey = s.y;
            if (s.shortenIn > 0) { // end the line shortenIn earlier, along its own direction
                double dx = ex - px, dy = ey - py, len = Math.hypot(dx, dy);
                double cut = Math.max(0, Math.min(s.shortenIn, len - MIN_LINE_IN)); // never shorter than MIN_LINE_IN
                if (len > 1e-6) { ex -= dx / len * cut; ey -= dy / len * cut; }
            }
            if (s.backIn != 0) { // away from the goal that this shot tracks
                double[] g = goalFor(ey);
                double dx = ex - g[0], dy = ey - g[1], len = Math.hypot(dx, dy);
                if (len > 1e-6) { ex += dx / len * s.backIn; ey += dy / len * s.backIn; }
            }
            Pose to = poseFactory.of(ex, ey, b);
            // A line from a point to (almost) the same point has 0 length: do not build it, just do its actions.
            final boolean zeroLength = Math.hypot(ex - px, ey - py) < 0.25;
            Path path = null;
            if (!zeroLength) {
                if (s.via.isEmpty()) {
                    path = line(from, to).linear(from, to);
                } else if (s.via.size() == 1) {
                    path = curve(from, poseFactory.of(s.via.get(0)[0], s.via.get(0)[1], a), to).linear(from, to);
                } else {
                    path = curve(from, poseFactory.of(s.via.get(0)[0], s.via.get(0)[1], a),
                            poseFactory.of(s.via.get(1)[0], s.via.get(1)[1], a), to).linear(from, to);
                }
                if (APPLY_PATH_SPEED && speed < 1.0) path = path.with(Constants.foresightConfig.maxPathSpeed.at(speed));
            }
            final Path drivePath = path;
            final double endX = ex, endY = ey;

            final double startYNow = py;
            if (shootStart) all.add(instant(() -> shootHere(startYNow)));
            all.add(parallel(
                    zeroLength ? instant(() -> { }) : followUntilStalled(drivePath),
                    instant(() -> {
                        if (flowerDown) mech.flowerDown();
                        if (flowerUp) mech.flowerUp();
                        if (intake) { mech.pivotDown(); mech.intakeOut(); } // intake and outtake are swapped on this robot
                    })));
            if (s.holdMs > 0) { final long holdMs = s.holdMs; all.add(instant(() -> pause(holdMs))); }
            if (intake) all.add(instant(() -> { mech.intakeStop(); mech.pivotUp(); }));
            if (shootEnd) all.add(instant(() -> shootHere(endY)));
            if (homeTurret) all.add(instant(() -> { mech.aimStraightAhead(); pause(TURRET_HOME_MS); }));

            px = endX; py = endY;
        }
        return sequential(all.toArray(new Command[0]));
    }

    /** (0.7) at the end of the name -> 0.7, no number -> 1. */
    /** Drive the path, but stop it if the robot has not moved for STALL_MS. */
    private Command followUntilStalled(Path path) {
        return lazy(() -> {
            final double[] ref = { follower.pose().x(), follower.pose().y() };
            final long[] since = { System.currentTimeMillis() };
            return follow(follower, path).until(() -> {
                double dx = follower.pose().x() - ref[0];
                double dy = follower.pose().y() - ref[1];
                long now = System.currentTimeMillis();
                if (Math.hypot(dx, dy) > STALL_MIN_MOVE_IN) {
                    ref[0] = follower.pose().x();
                    ref[1] = follower.pose().y();
                    since[0] = now;
                    return false;
                }
                return now - since[0] >= STALL_MS;
            });
        });
    }

    /** The red cell this shot tracks at this Y: {x, y}. */
    private static double[] goalFor(double fieldY) {
        return fieldY >= SHOT_CELL1_MIN_Y
                ? new double[]{RobotConfig.RED_CELL1_X, RobotConfig.RED_CELL1_Y}
                : new double[]{RobotConfig.RED_CELL2_X, RobotConfig.RED_CELL2_Y};
    }

    private static double speedOf(String name) {
        Matcher m = Pattern.compile("\\(([0-9]*\\.?[0-9]+)\\)\\s*$").matcher(name.trim());
        if (!m.find()) return 1.0;
        double v = Double.parseDouble(m.group(1));
        return Math.max(0.05, Math.min(1.0, v));
    }

    private static double normDeg(double deg) {
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    private static double tangentDeg(double x0, double y0, double x1, double y1) {
        double deg = Math.toDegrees(Math.atan2(y1 - y0, x1 - x0));
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    private static double tangentReverseDeg(double x0, double y0, double x1, double y1) {
        double deg = Math.toDegrees(Math.atan2(y1 - y0, x1 - x0)) + 180.0;
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    // ===================== SHOOT / WAIT =====================

    /** Track the right goal for this Y, spin up, wait until aimed and at speed, feed, stop. */
    private void shootHere(double fieldY) {
        shotsStarted++;
        double previousFeedSign = AutoActions.AUTO_FEED_SIGN;
        AutoActions.AUTO_FEED_SIGN = -1; // swapped like the intake: feed with the reversed direction
        try {
            shootHereInner(fieldY);
        } finally {
            AutoActions.AUTO_FEED_SIGN = previousFeedSign;
        }
    }

    private void shootHereInner(double fieldY) {
        mech.trackGoal(true, fieldY >= SHOT_CELL1_MIN_Y);
        mech.stopShoot();
        mech.spinUpForDistance(RobotConfig.AUTO_RPM_OFFSET);

        long readyDeadline = System.currentTimeMillis() + RobotConfig.AUTO_READY_TIMEOUT_MS;
        double refX = follower.pose().x(), refY = follower.pose().y();
        long refMs = System.currentTimeMillis();
        boolean settled = false;
        while (opModeIsActive() && !(mech.isReadyToShoot() && settled) && System.currentTimeMillis() < readyDeadline) {
            // settled = moved less than SETTLE_MOVE_IN over the last SETTLE_MS (shoot standing still, aimed, at speed)
            long now = System.currentTimeMillis();
            if (now - refMs >= SETTLE_MS) {
                settled = Math.hypot(follower.pose().x() - refX, follower.pose().y() - refY) < SETTLE_MOVE_IN;
                refX = follower.pose().x(); refY = follower.pose().y(); refMs = now;
            }
            follower.update();
            mech.update();
            mech.addTelemetry(telemetry);
            telemetry.addData("shots started", shotsStarted);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.update();
        }
        if (!opModeIsActive()) return;

        if (mech.isReadyToShoot()) mech.shoot(); else mech.shootNow(); // timed out: feed anyway
        pause((long) (RobotConfig.AUTO_SHOOT_DURATION_SEC * 1000));
        mech.stopShoot();
        mech.intakeStop();
    }

    /** Wait while keeping the pose and turret updated. */
    private void pause(long ms) {
        long end = System.currentTimeMillis() + ms;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            follower.update();
            mech.update();
            mech.addTelemetry(telemetry);
            telemetry.addData("shots started", shotsStarted);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.update();
        }
    }
}