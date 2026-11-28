package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.*;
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

@Autonomous(name = "Blue1Tip", group = "Autonomous")
public class OneTipBlue extends LinearOpMode {

    public static long SHOT_FEED_MS = 1500;

    private Follower follower;
    private AutoActions mech;
    private Servo stopper;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 180);
    private final Pose path1 = poseFactory.of(8.1335, 8.1199, 180);
    private final Pose point2Start = poseFactory.of(8.1335, 8.1199, 180);
    private final Pose point2 = poseFactory.of(56.3805, 8.0137, 180);
    private final Pose point3Start = poseFactory.of(56.3805, 8.0137, 180);
    private final Pose point3 = poseFactory.of(10.4949, 93.937, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                driveWithIntake(path1()),
                intakePath(path2()),
                instant(() -> shootAtCurrentPose()),
                driveWithIntake(path3())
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
        stopper.setPosition(RobotConfig.STOP_BLOCKING);

        // Match the other NATS autos: keep the turret at its captured zero during INIT.
        mech.aimStraightAhead();

        telemetry.addLine("One Tip Blue ready");
        telemetry.addLine("Turret stays straight ahead until START.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            mech.stopAll();
            stopper.setPosition(RobotConfig.STOP_BLOCKING);
            return;
        }

        // Begin Blue Cell 2 tracking only after START, using the follower's configured start pose.
        mech.trackGoal(false, false);

        // Shoot the preload from the starting pose.
        shootAtCurrentPose();
        if (!opModeIsActive()) {
            mech.stopAll();
            return;
        }

        Command route = autoRoutine();
        schedule(route);
        while (opModeIsActive() && Scheduler.isScheduled(route)) {
            follower.update();
            Scheduler.execute();
            mech.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", Math.toDegrees(follower.pose().heading()));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            mech.addTelemetry(telemetry);
            telemetry.update();
        }

        mech.stopAll();
        stopper.setPosition(RobotConfig.STOP_BLOCKING);
    }

    private void shootAtCurrentPose() {
        double previousFeedSign = AutoActions.AUTO_FEED_SIGN;
        AutoActions.AUTO_FEED_SIGN = -1; // reverse the intake while feeding a shot
        try {
            mech.stopShoot();
            stopper.setPosition(RobotConfig.STOP_BLOCKING);
            mech.spinUpForDistance(RobotConfig.AUTO_RPM_OFFSET + 250);

            long readyDeadline = System.currentTimeMillis() + RobotConfig.AUTO_READY_TIMEOUT_MS;
            while (opModeIsActive() && !mech.isReadyToShoot()
                    && System.currentTimeMillis() < readyDeadline) {
                follower.update();
                mech.update();
                mech.addTelemetry(telemetry);
                telemetry.update();
            }
            if (!opModeIsActive()) return;

            if (mech.isReadyToShoot()) mech.shoot();
            else mech.shootNow();
            stopper.setPosition(RobotConfig.STOP_DOWN);

            long feedDeadline = System.currentTimeMillis() + SHOT_FEED_MS;
            while (opModeIsActive() && System.currentTimeMillis() < feedDeadline) {
                follower.update();
                mech.update();
                mech.addTelemetry(telemetry);
                telemetry.addData("Stopper position", stopper.getPosition());
                telemetry.update();
            }
        } finally {
            mech.stopShoot();
            mech.intakeStop();
            stopper.setPosition(RobotConfig.STOP_BLOCKING);
            AutoActions.AUTO_FEED_SIGN = previousFeedSign;
        }
    }

    /** Run the intake at full power while driving; stop it when the path ends. */
    private Command driveWithIntake(Path path) {
        return sequential(
                parallel(
                        follow(follower, path),
                        instant(() -> {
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

    /** Track the goal while running the intake in reverse from point 1 to point 2. */
    private Command intakePath(Path path) {
        return sequential(
                parallel(
                        follow(follower, path),
                        instant(() -> {
                            mech.stopBlocking();
                            stopper.setPosition(RobotConfig.STOP_BLOCKING);
                            mech.pivotDown();
                            mech.intakeOut();
                        })
                ),
                instant(() -> {
                    mech.intakeStop();
                    stopper.setPosition(RobotConfig.STOP_BLOCKING);
                    mech.pivotUp();
                    pauseAfterIntake();
                })
        );
    }

    /** Pause at point 2 while keeping localization and turret control updated. */
    private void pauseAfterIntake() {
        long pauseDeadline = System.currentTimeMillis() + 1000;
        while (opModeIsActive() && System.currentTimeMillis() < pauseDeadline) {
            follower.update();
            mech.update();
            idle();
        }
    }

    public Path path1() {
        return Paths.line(start, path1)
                .linear(start, path1)
                .with(Constants.foresightConfig.maxPathSpeed.at(0.3));
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }
}
