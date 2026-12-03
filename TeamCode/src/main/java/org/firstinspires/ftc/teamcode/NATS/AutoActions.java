package org.firstinspires.ftc.teamcode.NATS;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Auto-side actions for the NATS mechanisms:
 *
 * 3 MAIN ACTIONS:
 * 1. intake()  - Intake spins inward to intake, Stopper is CLOSED (blocking).
 * 2. outtake() - Intake spins outward (reversed), Stopper is CLOSED (blocking).
 * 3. shoot()   - Stopper OPENS and intake spins to feed for 1.5 seconds (or custom duration).
 *
 * Call update() EVERY loop.
 */
public class AutoActions {

    private final Turret turret = new Turret();
    private final Shooter shooter = new Shooter();
    private final ShooterRegression regression;
    private final DcMotorEx intake, intake2;
    private final Servo flowerServo, stopServo;          // may be null if the robot no longer has them
    private final Servo pivotLeft, pivotRight;            // intake pivot (2 servos)
    private final Follower follower;

    private static final double STRAIGHT_AHEAD_LOOKAHEAD_IN = 24.0;

    public static double AUTO_INTAKE_SIGN = 1;
    public static double AUTO_FEED_SIGN = 1;

    private double targetX = 0;
    private double targetY = 0;
    private boolean tracking = true;
    private double lastIntakePower = -999;
    private boolean straightAhead = true;

    // ---- Shooting state machine ----
    private boolean shooting = false;
    private double shootStartTimeSec = 0;
    private double shootDurationSec = 1.5;

    private double distance = 0;   // distance to the tracked goal (telemetry only)
    private double poseX = 0, poseY = 0; // robot field position: what the RPM table uses
    private double commandedRpm = 0;
    private double lastFlowerPos = RobotConfig.FLOWER_UP; // last position sent to the flower servo

    /**
     * @param hw       hardware map
     * @param follower the auto's Pedro follower; its pose feeds the turret and the distance regression.
     *                 May be null (tracking is then skipped, distance stays 0).
     */
    public AutoActions(HardwareMap hw, Follower follower) {
        this.follower = follower;
        initTurret(hw);
        shooter.init(hw);
        regression = new ShooterRegression(RobotConfig.REGRESSION_DEGREE);

        intake = hw.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_1);
        intake2 = hw.get(DcMotorEx.class, RobotConfig.INTAKE_MOTOR_2);
        intake.setDirection(RobotConfig.INTAKE_MOTOR_1_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intake2.setDirection(RobotConfig.INTAKE_MOTOR_2_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setPower(0);
        intake2.setPower(0);

        flowerServo = hw.tryGet(Servo.class, RobotConfig.FLOWER_SERVO);
        stopServo = hw.tryGet(Servo.class, RobotConfig.STOP_SERVO);
        if (flowerServo != null) flowerServo.setPosition(RobotConfig.FLOWER_UP);
        if (stopServo != null) stopServo.setPosition(RobotConfig.STOP_BLOCKING);

        pivotLeft = hw.tryGet(Servo.class, RobotConfig.PIVOT_SERVO_LEFT);
        pivotRight = hw.tryGet(Servo.class, RobotConfig.PIVOT_SERVO_RIGHT);
        pivotUp();

        targetX = turret.getGoalX();
        targetY = turret.getGoalY();
        if (follower != null) updateDistance(follower.pose());
    }

    private void initTurret(HardwareMap hw) {
        VoltageComp.init(hw);
        turret.turret = TurretInitializer.initMotor(hw);
        turret.zeroTicks = TurretInitializer.initZeroTicks(turret.turret, RobotConfig.USE_AUTO_END_POSE);
        TurretInitializer.configureStockPid(turret.turret);
        turret.follower = follower;
    }

    // ===================== 3 MAIN ACTIONS =====================

    /**
     * ACTION 1: INTAKE
     * Intake motors spin inward, Stopper is CLOSED (blocking).
     */
    public void intake() {
        shooting = false;
        stopBlocking();
        setIntakePower(RobotConfig.INTAKE_POWER * AUTO_INTAKE_SIGN);
    }

    /** Alias for {@link #intake()} */
    public void intakeIn() { intake(); }
    /** Alias for {@link #intake()} */
    public void intakeInBoth() { intake(); }

    /**
     * ACTION 2: OUTTAKE
     * Intake motors spin outward (reversed), Stopper is CLOSED (blocking).
     */
    public void outtake() {
        shooting = false;
        stopBlocking();
        setIntakePower(-RobotConfig.INTAKE_POWER * AUTO_INTAKE_SIGN);
    }

    /** Alias for {@link #outtake()} */
    public void intakeOut() { outtake(); }

    public void intakeOut(double powerScale) {
        shooting = false;
        stopBlocking();
        double scale = Range.clip(powerScale, 0.0, 1.0);
        setIntakePower(-RobotConfig.INTAKE_POWER * AUTO_INTAKE_SIGN * scale);
    }

    /** Stop intake motors and keep Stopper CLOSED. */
    public void intakeStop() {
        shooting = false;
        stopBlocking();
        setIntakePower(0);
    }

    /**
     * ACTION 3: SHOOT
     * Stopper OPENS and intake motors spin to feed for 1.5 seconds (or AUTO_SHOOT_DURATION_SEC).
     */
    public void shoot() {
        shoot(RobotConfig.AUTO_SHOOT_DURATION_SEC);
    }

    /**
     * Shoot with a specified duration in seconds.
     * Stopper OPENS and intake motors spin to feed for the specified duration.
     */
    public void shoot(double durationSec) {
        shooting = true;
        shootStartTimeSec = System.nanoTime() / 1e9;
        shootDurationSec = durationSec;
        stopDown(); // Stopper opens
        setIntakePower(RobotConfig.INTAKE_POWER * AUTO_FEED_SIGN * RobotConfig.SHOOT_FEED_SCALE);
    }

    /** Immediate shoot alias */
    public void shootNow() {
        shoot(RobotConfig.AUTO_SHOOT_DURATION_SEC);
    }

    /**
     * Run the intake the OTHER way to the feed for a split second after a shot, to clear the stopper.
     * The stopper stays where it is; call stopShoot() / intakeStop() when the pulse is over.
     */
    public void stopperClean() {
        shooting = false;
        setIntakePower(-RobotConfig.INTAKE_POWER * AUTO_FEED_SIGN * RobotConfig.STOPPER_CLEAN_POWER);
    }

    /** Cancel shooting and close stopper. */
    public void stopShoot() {
        shooting = false;
        stopBlocking();
        setIntakePower(0);
    }

    public boolean isShooting() { return shooting; }
    public boolean isFeeding() { return shooting; }

    // ===================== LOOP =====================

    /** Run the turret tracker, the flywheel controller and the gated feed. Call every loop. */
    public void update() {
        update(follower != null ? follower.pose() : null);
    }

    /** Same as {@link #update()} but with a pose you already have. */
    public void update(Pose pose) {
        VoltageComp.update();
        if (regression.getRequestedDegree() != RobotConfig.REGRESSION_DEGREE) regression.refit(RobotConfig.REGRESSION_DEGREE);
        if (pose != null) PoseStorage.lastPose = pose;

        if (pose != null) {
            updateDistance(pose);
            if (straightAhead) {
                double h = pose.heading();
                turret.updateTurret(pose,
                        pose.x() + STRAIGHT_AHEAD_LOOKAHEAD_IN * Math.cos(h),
                        pose.y() + STRAIGHT_AHEAD_LOOKAHEAD_IN * Math.sin(h),
                        tracking);
            } else {
                turret.updateTurret(pose, targetX, targetY, tracking);
            }
        }

        shooter.setFeeding(shooting);
        shooter.update();

        // Manage timed shoot action
        if (shooting) {
            double now = System.nanoTime() / 1e9;
            if (now - shootStartTimeSec >= shootDurationSec) {
                stopShoot(); // 1.5 seconds elapsed: stop shoot, close stopper
            } else {
                stopDown(); // Stopper stays open during shoot
                setIntakePower(RobotConfig.INTAKE_POWER * AUTO_FEED_SIGN * RobotConfig.SHOOT_FEED_SCALE);
            }
        }
    }

    private void setIntakePower(double power) {
        if (Math.abs(power - lastIntakePower) > 0.001 || (power == 0 && lastIntakePower != 0)) {
            intake.setPower(power);
            intake2.setPower(power);
            lastIntakePower = power;
        }
    }

    private void updateDistance(Pose pose) {
        distance = Math.hypot(pose.x() - targetX, pose.y() - targetY);
        poseX = pose.x();
        poseY = pose.y();
    }

    // ===================== TURRET / TRACKING =====================

    public void aimAt(double fieldX, double fieldY) {
        targetX = fieldX;
        targetY = fieldY;
        tracking = true;
    }

    public void aimAtSelectedGoal() {
        straightAhead = false;
        aimAt(turret.getGoalX(), turret.getGoalY());
    }

    public void trackGoal(boolean red, boolean cell1) {
        straightAhead = false;
        turret.selectGoal(red, cell1);
        aimAt(turret.getGoalX(), turret.getGoalY());
    }

    public void aimStraightAhead() { straightAhead = true; }
    public void resumeTracking() { straightAhead = false; }
    public boolean isStraightAhead() { return straightAhead; }

    public void setTracking(boolean on) {
        tracking = on;
        if (!on) {
            Pose pose = follower != null ? follower.pose() : null;
            if (pose != null) {
                turret.updateTurret(pose, targetX, targetY, false);
            } else {
                turret.setOpenLoopPower(0);
            }
        }
    }

    public boolean isTracking() { return tracking; }
    public double getTargetX() { return targetX; }
    public double getTargetY() { return targetY; }

    public boolean isAimed() { return isAimed(RobotConfig.TURRET_AIM_TOLERANCE_DEG); }
    public boolean isAimed(double toleranceDeg) { return Math.abs(getTurretErrorDeg()) <= toleranceDeg; }

    public double getTurretTargetDeg() { return turret.getTarget(); }
    public double getTurretAngleDeg() { return turret.getAngle(); }
    public double getTurretErrorDeg() { return turret.getError(); }

    // ===================== SHOOTER =====================

    public void spinUp(double rpm) {
        commandedRpm = Math.max(0, rpm);
        shooter.setTargetRpm(commandedRpm);
    }

    public void spinUpForDistance() {
        spinUp(regression.predict(poseX, poseY, targetX, targetY, !turret.isRedAlliance(), shooter.getVoltage(), RobotConfig.SHOOTER_MIN_RPM, Double.MAX_VALUE));
    }

    public void spinUpForDistance(double rpmOffset) {
        spinUp(regression.predict(poseX, poseY, targetX, targetY, !turret.isRedAlliance(), shooter.getVoltage(), RobotConfig.SHOOTER_MIN_RPM, Double.MAX_VALUE) + rpmOffset);
    }

    public void spinDown() {
        commandedRpm = 0;
        stopShoot();
        shooter.setTargetRpm(0);
    }

    public boolean isShooterAtSpeed() { return shooter.atSpeed(); }
    public double getShooterRpm() { return shooter.getRpm(); }
    public double getShooterTargetRpm() { return shooter.getTargetRpm(); }
    public double getAutoRpm() { return commandedRpm; }
    public double getDistanceToTarget() { return distance; }

    public boolean isReadyToShoot() { return isAimed() && isShooterAtSpeed(); }

    // ===================== FLOWER / STOP SERVOS =====================

    public void flowerUp() {
        lastFlowerPos = RobotConfig.FLOWER_UP;
        if (flowerServo != null) flowerServo.setPosition(lastFlowerPos);
    }

    public void flowerDown() {
        lastFlowerPos = RobotConfig.FLOWER_DOWN;
        if (flowerServo != null) flowerServo.setPosition(lastFlowerPos);
    }

    private static double round2(double v) { return Math.round(v * 100.0) / 100.0; }

    public void stopDown() { if (stopServo != null) stopServo.setPosition(RobotConfig.STOP_DOWN); }
    public void stopBlocking() { if (stopServo != null) stopServo.setPosition(RobotConfig.STOP_BLOCKING); }

    // ===================== INTAKE PIVOT (2 servos) =====================

    public void setPivot(double pos) {
        if (pivotLeft != null) pivotLeft.setPosition(pos);
        if (pivotRight != null) pivotRight.setPosition(RobotConfig.PIVOT_RIGHT_REVERSED ? 1.0 - pos : pos);
    }
    public void pivotUp() { setPivot(RobotConfig.PIVOT_UP); }
    public void pivotDown() { setPivot(RobotConfig.PIVOT_DOWN); }
    public void pivotMid() { setPivot(RobotConfig.PIVOT_MID); }

    // ===================== TEARDOWN =====================

    public void stopAll() {
        tracking = false;
        turret.setOpenLoopPower(0);
        spinDown();
        intakeStop();
        flowerUp(); // the flower intake is held up unless a path says down
        pivotUp();
    }

    public Turret getTurret() { return turret; }
    public Shooter getShooter() { return shooter; }
    public ShooterRegression getRegression() { return regression; }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter RPM", "%.0f / %.0f", getShooterRpm(), getShooterTargetRpm());
        telemetry.addData("Ready to shoot", isReadyToShoot());
        telemetry.addData("Turret error (deg)", "%.1f", getTurretErrorDeg());
        telemetry.addData("flower servo", flowerServo == null
                ? "MISSING - no \"flower\" servo in the config"
                : "cmd " + round2(lastFlowerPos) + " now " + round2(flowerServo.getPosition()));
        telemetry.addData("pivot servos", (pivotLeft == null || pivotRight == null)
                ? "MISSING - check pivotL / pivotR" : "ok");
    }
}