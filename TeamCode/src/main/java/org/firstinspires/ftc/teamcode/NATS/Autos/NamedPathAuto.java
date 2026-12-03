package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.lazy;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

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
 *   "intake"            intake motors run (swapped direction) and the pivot goes down for the whole path
 *   "flower down"       flower intake goes down, and stays down through the "intake" paths that follow
 *   "flower up"         flower intake goes back up as the path starts
 *                       The flower intake is HELD UP on any other path, and the intake motors run
 *                       whenever the flower is down or the path name says "intake".
 *   "midway"            with "flower down" / "flower up": do it half way along the path instead of at its start
 *   "wait 0.5sec"       wait that long at the END of the path (the intake keeps running while it waits)
 *   "shoot at start"    shoot BEFORE driving the path
 *   "shoot at end"      shoot AFTER driving the path (also matches "and shoot at end")
 *   "home turret" or "turret home..."   turret back to 0 deg after the path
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
     * When the auto timer reaches this (ms after START) the drive motors are cut and left FLOATING (not braking),
     * whatever the robot is doing. The auto period is 30 s.
     */
    public static long AUTO_TIME_LIMIT_MS = 30000;
    /** A line can never be shorter than this (Pedro cannot follow a 0 length line). */
    public static double MIN_LINE_IN = 1.5;
    /**
     * true  = the (0.7) / (0.5) in a path name caps that path's speed (maxPathSpeed).
     * false = every path runs at full speed. OneTipBlue only caps ONE path; this auto capped most of them,
     *         which can make the follower stutter. Turn it on again once the driving is smooth.
     */
    public static boolean APPLY_PATH_SPEED = false;
    /**
     * Optional cap on how long the flower intake stays down. It goes back up when this runs out.
     * 0 = stay down for the whole "flower down" path, then up at the end of it (the normal setting).
     */
    public static long FLOWER_DOWN_MS = 0;
    /** Servo positions are re-sent this often, so a servo that missed a command still gets one. */
    public static long SERVO_REFRESH_MS = 250;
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
        final List<double[]> via = new ArrayList<>(); // bezier control points, in order (1 or 2)
        double backIn = 0;
        double shortenIn = 0;
        long holdMs = 0;

        public Step(String name, double x, double y) { this.name = name; this.x = x; this.y = y; }

        /** Linear heading from startDeg to endDeg. */
        public Step heading(double startDeg, double endDeg) { this.startDeg = startDeg; this.endDeg = endDeg; return this; }
        /** Face away from the direction of travel (tangential, reversed). */
        public Step tangentReverse() { this.tangentReverse = true; return this; }
        /** Move the end point this many inches directly AWAY from the goal it shoots at (shoot from farther back). */
        Step back(double inches) { this.backIn = inches; return this; }
        /** Make this line shorter: pull its end point back toward where it starts by this many inches. */
        Step shorten(double inches) { this.shortenIn = inches; return this; }
        /** Wait this long at the END of the line (intake keeps running while it waits). */
        Step hold(long ms) { this.holdMs = ms; return this; }
        /** Add a bezier control point (call twice for 2 control points). */
        public Step via(double cx, double cy) { this.via.add(new double[]{cx, cy}); return this; }
    }

    /**
     * Extra turret aim offset (degrees) for this auto only. It is ADDED to RobotConfig.TURRET_AIM_OFFSET_DEG while the
     * auto runs and taken off again when it ends, so TeleOp is not affected. 0 = none.
     */
    protected double turretOffsetDeg() { return 0; }

    protected abstract double startX();
    protected abstract double startY();
    protected abstract double startHeadingDeg();
    protected abstract List<Step> steps();

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(poseFactory.of(startX(), startY(), startHeadingDeg()));
        follower.update();
        mech = new AutoActions(hardwareMap, follower);
        mech.aimStraightAhead(); // turret stays at its zero during INIT
        // No path has run yet, so nothing is going down: hold the flower intake up.
        setFlowerDown(false);
        intakePath = false;
        holdServos();

        List<Step> steps = steps();
        telemetry.addData("Auto", getClass().getSimpleName());
        for (int i = 0; i < steps.size(); i++) telemetry.addLine((i + 1) + ". " + steps.get(i).name);
        telemetry.addLine("Turret straight ahead until START.");
        telemetry.update();

        waitForStart();
        if (isStopRequested()) { mech.stopAll(); return; }
        autoStartMs = System.currentTimeMillis();
        final double savedAimOffset = RobotConfig.TURRET_AIM_OFFSET_DEG;
        RobotConfig.TURRET_AIM_OFFSET_DEG = savedAimOffset + turretOffsetDeg();

        try {
            Command route = buildRoute(steps);
            schedule(route);
            while (running() && Scheduler.isScheduled(route)) {
                if (UPDATE_FOLLOWER_IN_LOOP) follower.update();
                Scheduler.execute();
                mech.update();
                holdServos(); // lets the flower-down timeout put the flower back up while driving
                savePose();
                mech.addTelemetry(telemetry);
                telemetry.addData("flower intake", flowerDownByName ? "DOWN" : "UP");
                telemetry.addData("intake pivot", intakePath ? "DOWN" : "UP");
                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));
                telemetry.update();
            }
            final boolean timedOut = timeUp();
            if (timedOut) { // the timer ran out mid-path: drop the path, cut the drive power and let the wheels float
                Scheduler.reset();
                floatDrive();
            }
            // Auto is done: nothing is going down any more, so stow the flower intake and the pivot.
            setFlowerDown(false);
            intakePath = false;
            holdServos();
            mech.stopAll();
            // Hold the end pose until the auto ends, keeping the saved pose current for TeleOp.
            while (opModeIsActive()) {
                if (timedOut) { floatDrive(); mech.update(); } // never call follower.update() again: it would drive/hold
                else { follower.update(); mech.update(); savePose(); }
            }
        } finally {
            RobotConfig.TURRET_AIM_OFFSET_DEG = savedAimOffset; // put the TeleOp offset back
            savePose(); // also runs when STOP is pressed early
        }
    }

    // ===================== AUTO TIMER / FLOAT =====================

    private long autoStartMs = 0;

    private boolean timeUp() { return autoStartMs > 0 && System.currentTimeMillis() - autoStartMs >= AUTO_TIME_LIMIT_MS; }

    private boolean running() { return opModeIsActive() && !timeUp(); }

    /** Cut power to the four drive motors and let them FLOAT (coast), not brake. */
    private void floatDrive() {
        for (String name : new String[]{"FL", "FR", "BL", "BR"}) { // the names in pedro/Constants
            DcMotor m = hardwareMap.tryGet(DcMotor.class, name);
            if (m == null) continue;
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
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
            boolean midway = n.contains("midway"); // the flower action happens half way along the path, not at its start
            boolean homeTurret = n.contains("home turret") || n.contains("turret home"); // "Home turret", "Turret homed", "Drive turret home"
            double speed = speedOf(s.name);

            double a = s.tangentReverse ? tangentReverseDeg(px, py, s.x, s.y) : s.startDeg;
            double b = s.tangentReverse ? a : s.endDeg;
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

            // The path NAME sets the servos before the path drives: "flower down" puts the flower
            // intake down, "flower up" puts it up, an "intake" path leaves the flower alone (so it
            // stays down through the intake lines at the flower) and any other path puts it up.
            all.add(instant(() -> {
                if (midway && (flowerDown || flowerUp)) { /* the flower stays as it is until half way (see followUntilStalled) */ }
                else if (flowerDown) setFlowerDown(true);
                else if (flowerUp) setFlowerDown(false);
                else if (!intake) setFlowerDown(false);
                intakePath = intake;
                holdServos();
            }));

            all.add(zeroLength ? instant(() -> {
                if (midway && flowerDown) setFlowerDown(true);   // nowhere to drive: just do it
                else if (midway && flowerUp) setFlowerDown(false);
                holdServos();
            }) : followUntilStalled(drivePath, midway ? (flowerDown ? 1 : (flowerUp ? -1 : 0)) : 0, endX, endY));
            // "wait 0.5sec" in the name = wait that long at the end of the path (the intake keeps running)
            final long holdMs = waitMsOf(s.name) > 0 ? waitMsOf(s.name) : s.holdMs;
            if (holdMs > 0) all.add(instant(() -> pause(holdMs)));
            // End of an intake line: the pivot comes up, but the intake keeps spinning while the flower is down.
            if (intake) all.add(instant(() -> { intakePath = false; holdServos(); }));
            if (shootEnd) all.add(instant(() -> shootHere(endY)));
            if (homeTurret) all.add(instant(() -> { mech.aimStraightAhead(); pause(TURRET_HOME_MS); }));

            px = endX; py = endY;
        }
        return sequential(all.toArray(new Command[0]));
    }

    /** (0.7) at the end of the name -> 0.7, no number -> 1. */
    /** Drive the path, but stop it if the robot has not moved for STALL_MS. */
    /**
     * @param midwayFlower 1 = put the flower intake DOWN, -1 = put it UP when the robot is half way to (endX, endY)
     *                     (half way = half the straight-line distance left); 0 = nothing.
     */
    private Command followUntilStalled(Path path, int midwayFlower, double endX, double endY) {
        return lazy(() -> {
            final double[] ref = { follower.pose().x(), follower.pose().y() };
            final long[] since = { System.currentTimeMillis() };
            final double total = Math.hypot(endX - follower.pose().x(), endY - follower.pose().y());
            final boolean[] midwayDone = { false };
            return follow(follower, path).until(() -> {
                if (timeUp()) return true;
                if (midwayFlower != 0 && !midwayDone[0]
                        && Math.hypot(endX - follower.pose().x(), endY - follower.pose().y()) <= total / 2) {
                    midwayDone[0] = true;
                    setFlowerDown(midwayFlower > 0);
                }
                holdServos(); // servos + intake keep following the path name while the path drives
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

    /** "wait 0.5sec" / "wait 1 sec" in a path name -> milliseconds, 0 if there is none. */
    private static long waitMsOf(String name) {
        Matcher m = Pattern.compile("wait\\s*([0-9]*\\.?[0-9]+)\\s*(?:sec|s)\\b", Pattern.CASE_INSENSITIVE).matcher(name);
        if (!m.find()) return 0;
        return Math.round(Double.parseDouble(m.group(1)) * 1000.0);
    }

    private static double speedOf(String name) {
        Matcher m = Pattern.compile("\\(([0-9]*\\.?[0-9]+)\\)\\s*$").matcher(name.trim());
        if (!m.find()) return 1.0;
        double v = Double.parseDouble(m.group(1));
        return Math.max(0.05, Math.min(1.0, v));
    }

    private static double tangentReverseDeg(double x0, double y0, double x1, double y1) {
        double deg = Math.toDegrees(Math.atan2(y1 - y0, x1 - x0)) + 180.0;
        while (deg > 180) deg -= 360;
        while (deg <= -180) deg += 360;
        return deg;
    }

    // ===================== SERVOS FROM THE PATH NAMES =====================

    /** A "flower down" path was seen and its FLOWER_DOWN_MS has not run out: the flower intake is down. */
    private boolean flowerDownByName = false;
    /** When the current "flower down" ends (0 = no timeout, stay down until a "flower up" path). */
    private long flowerDownUntilMs = 0;
    /** True only while an "intake ..." path is being driven: the intake pivot is down, motors on. */
    private boolean intakePath = false;
    /** Last state written to each servo, so holdServos() only writes when it changes. */
    private Boolean flowerDownSent = null;
    private Boolean pivotDownSent = null;
    private Boolean intakeSpinSent = null;
    /** When the servo positions were last sent (they are re-sent every SERVO_REFRESH_MS). */
    private long lastServoWriteMs = 0;

    /**
     * Hold the servos where the path names put them. The flower intake is up unless a "flower down"
     * path latched it down, and the intake pivot is down only while an "intake" path runs; every
     * other time both are held up, so neither servo is left in an old position.
     */
    private void holdServos() {
        // A "flower down" can be capped by FLOWER_DOWN_MS; once that has passed the flower goes back up.
        if (flowerDownByName && flowerDownUntilMs > 0 && System.currentTimeMillis() >= flowerDownUntilMs) {
            setFlowerDown(false);
        }
        long now = System.currentTimeMillis();
        boolean refresh = now - lastServoWriteMs >= SERVO_REFRESH_MS;
        boolean flowerDown = flowerDownByName;
        if (refresh || flowerDownSent == null || flowerDownSent.booleanValue() != flowerDown) {
            if (flowerDown) mech.flowerDown(); else mech.flowerUp();
            flowerDownSent = flowerDown;
        }
        boolean pivotDown = intakePath;
        if (refresh || pivotDownSent == null || pivotDownSent.booleanValue() != pivotDown) {
            if (pivotDown) mech.pivotDown(); else mech.pivotUp();
            pivotDownSent = pivotDown;
        }
        // Intake motors run whenever the flower is down or the path name says "intake". The shot
        // owns the intake while it feeds, so leave it alone then.
        boolean intakeSpin = intakePath || flowerDownByName;
        if (!mech.isShooting() && (refresh || intakeSpinSent == null || intakeSpinSent.booleanValue() != intakeSpin)) {
            if (intakeSpin) mech.intakeOut(); else mech.intakeStop(); // intake and outtake are swapped on this robot
            intakeSpinSent = intakeSpin;
        }
        lastServoWriteMs = now;
    }

    /** "Flower down" for FLOWER_DOWN_MS, then the timer puts it back up (0 = until "flower up"). */
    private void setFlowerDown(boolean down) {
        flowerDownByName = down;
        flowerDownUntilMs = down && FLOWER_DOWN_MS > 0 ? System.currentTimeMillis() + FLOWER_DOWN_MS : 0;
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
        while (running() && !(mech.isReadyToShoot() && settled) && System.currentTimeMillis() < readyDeadline) {
            // settled = moved less than SETTLE_MOVE_IN over the last SETTLE_MS (shoot standing still, aimed, at speed)
            long now = System.currentTimeMillis();
            if (now - refMs >= SETTLE_MS) {
                settled = Math.hypot(follower.pose().x() - refX, follower.pose().y() - refY) < SETTLE_MOVE_IN;
                refX = follower.pose().x(); refY = follower.pose().y(); refMs = now;
            }
            follower.update();
            mech.update();
            holdServos(); // the flower-down timeout can run out during a shot or a wait
            mech.addTelemetry(telemetry);
            telemetry.addData("shots started", shotsStarted);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.update();
        }
        if (!running()) return;

        if (mech.isReadyToShoot()) mech.shoot(); else mech.shootNow(); // timed out: feed anyway
        pause((long) (RobotConfig.AUTO_SHOOT_DURATION_SEC * 1000));
        mech.stopperClean(); // split second the other way, to clean the stopper
        pause((long) (RobotConfig.STOPPER_CLEAN_SEC * 1000));
        mech.stopShoot();
        mech.intakeStop();
    }

    /** Wait while keeping the pose and turret updated. */
    private void pause(long ms) {
        long end = System.currentTimeMillis() + ms;
        while (running() && System.currentTimeMillis() < end) {
            follower.update();
            mech.update();
            holdServos(); // the flower-down timeout can run out during a shot or a wait
            mech.addTelemetry(telemetry);
            telemetry.addData("shots started", shotsStarted);
            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.update();
        }
    }
}