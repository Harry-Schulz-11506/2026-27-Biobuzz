package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.NATS.AutoActions;
import org.firstinspires.ftc.teamcode.NATS.RobotConfig;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "TwotipRed", group = "Autonomous")
public class TwoTipRed extends LinearOpMode {

    public static long SHOT_FEED_MS = 1500;
    private static final double SHOT_POSITION_TOLERANCE_IN = 12.0;
    private static final double FIRST_SHOT_X = 56.0;
    private static final double FIRST_SHOT_Y = 7.0;
    private static final double FINAL_SHOT_X = 55.0;
    private static final double FINAL_SHOT_Y = 120.0;

    private Follower follower;
    private AutoActions mech;
    private Servo stopper;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 180);
    private final Pose shootstart = poseFactory.of(9.4772, 8.2878, 180);
    private final Pose intakeStart = poseFactory.of(9.4772, 8.2878, 180);
    private final Pose intake = poseFactory.of(56.3287, 7.8583, 180);
    private final Pose shootendStart = poseFactory.of(56.3287, 7.8583, 180);
    private final Pose shootend = poseFactory.of(46.7646, 124.4713, 90);
    private final Pose shootendControl1 = poseFactory.of(0, 72.8002, 0);
    private final Pose intake_2Start = poseFactory.of(46.7646, 124.4713, 90);
    private final Pose intake_2 = poseFactory.of(46.7969, 131.1706, 90);
    private final Pose intake_3 = poseFactory.of(46.9371, 123.9224, 91.1088);
    private final Pose shootStart = poseFactory.of(46.9371, 123.9224, 90);
    private final Pose shoot = poseFactory.of(20.1298, 46.7106, 180);
    private final Pose shootControl1 = poseFactory.of(14.8218, 95.3158, 0);
    private final Pose intake_4Start = poseFactory.of(20.1298, 46.7106, 180);
    private final Pose intake_4 = poseFactory.of(11.3215, 46.8843, 180);
    private final Pose intake_5Start = poseFactory.of(11.3215, 46.8843, 180);
    private final Pose intake_5 = poseFactory.of(21.1045, 46.7125, 180);
    private final Pose shootend_2Start = poseFactory.of(21.1045, 46.7125, 180);
    private final Pose shootend_2 = poseFactory.of(55.8184, 120.2665, 180);
    private final Pose shootend_2Control1 = poseFactory.of(15.8625, 113.1866, 0);
    private final Pose point10Start = poseFactory.of(55.8184, 120.2665, 180);
    private final Pose point10 = poseFactory.of(13.7579, 120.6773, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, shootstart()),
                driveWithIntake(intake()),
                follow(follower, shootend()),
                driveWithIntake(intake_2()),
                driveWithIntake(intake_3()),
                follow(follower, shoot()),
                driveWithIntake(intake_4()),
                driveWithIntake(intake_5()),
                follow(follower, shootend_2()),
                instant(() -> mech.trackGoal(true, true)),
                instant(() -> shootAtCurrentPose(FINAL_SHOT_X, FINAL_SHOT_Y)),
                follow(follower, path10())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        mech = new AutoActions(hardwareMap, follower);
        stopper = hardwareMap.get(Servo.class, RobotConfig.STOP_SERVO);
        closeStopper();
        try {
            mech.aimStraightAhead();
            waitForStart();
            if (isStopRequested()) return;

            mech.trackGoal(true, false);
            shootAtCurrentPose(FIRST_SHOT_X, FIRST_SHOT_Y);
            if (!opModeIsActive()) return;

            Command route = autoRoutine();
            schedule(route);
            while (opModeIsActive() && Scheduler.isScheduled(route)) {
                follower.update();
                Scheduler.execute();
                mech.update();
                addTelemetry();
            }
        } finally {
            mech.stopAll();
            closeStopper();
        }
    }

    private void shootAtCurrentPose(double targetX, double targetY) {
        Pose pose = follower.pose();
        double distance = Math.hypot(pose.x() - targetX, pose.y() - targetY);
        if (!Double.isFinite(distance) || distance > SHOT_POSITION_TOLERANCE_IN) {
            telemetry.addData("Shot skipped: not at goal position", "%.1f in away", distance);
            telemetry.update();
            return;
        }
        double previousFeedSign = AutoActions.AUTO_FEED_SIGN;
        AutoActions.AUTO_FEED_SIGN = -1;
        try {
            mech.stopShoot();
            closeStopper();
            mech.spinUpForDistance(RobotConfig.AUTO_RPM_OFFSET);
            long readyDeadline = System.currentTimeMillis() + RobotConfig.AUTO_READY_TIMEOUT_MS;
            while (opModeIsActive() && !mech.isReadyToShoot()
                    && System.currentTimeMillis() < readyDeadline) {
                updateMechanisms();
            }
            if (!opModeIsActive()) return;

            openStopper();
            if (mech.isReadyToShoot()) mech.shoot();
            else mech.shootNow();
            long feedDeadline = System.currentTimeMillis() + SHOT_FEED_MS;
            while (opModeIsActive() && System.currentTimeMillis() < feedDeadline) {
                updateMechanisms();
            }
        } finally {
            mech.stopShoot();
            mech.intakeStop();
            closeStopper();
            AutoActions.AUTO_FEED_SIGN = previousFeedSign;
        }
    }

    private void openStopper() {
        stopper.setPosition(RobotConfig.STOP_DOWN);
    }

    private void closeStopper() {
        if (stopper != null) stopper.setPosition(RobotConfig.STOP_BLOCKING);
    }

    private void updateMechanisms() {
        follower.update();
        mech.update();
        addTelemetry();
        idle();
    }

    private void addTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", pose.heading());
        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
        mech.addTelemetry(telemetry);
        telemetry.update();
    }

    private Command driveWithIntake(Path path) {
        return sequential(
                parallel(
                        follow(follower, path),
                        instant(() -> {
                            closeStopper();
                            mech.pivotDown();
                            mech.intakeOut();
                        })
                ),
                instant(() -> {
                    mech.intakeStop();
                    mech.pivotUp();
                })
        );
    }

    public Path shootstart() {
        return Paths.line(start, shootstart).linear(start, shootstart);
    }

    public Path intake() {
        return Paths.line(intakeStart, intake).linear(intakeStart, intake);
    }

    public Path shootend() {
        return Paths.curve(shootendStart, shootendControl1, shootend).linear(shootendStart, shootend);
    }

    public Path intake_2() {
        return Paths.line(intake_2Start, intake_2).linear(intake_2Start, intake_2);
    }

    public Path intake_3() {
        return Paths.line(intake_2, intake_3).reverseTangent();
    }

    public Path shoot() {
        return Paths.curve(shootStart, shootControl1, shoot).linear(shootStart, shoot);
    }

    public Path intake_4() {
        return Paths.line(intake_4Start, intake_4).linear(intake_4Start, intake_4);
    }

    public Path intake_5() {
        return Paths.line(intake_5Start, intake_5).linear(intake_5Start, intake_5);
    }

    public Path shootend_2() {
        return Paths.curve(shootend_2Start, shootend_2Control1, shootend_2).linear(shootend_2Start, shootend_2);
    }

    public Path path10() {
        return Paths.line(point10Start, point10).linear(point10Start, point10);
    }
}
