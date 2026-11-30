package org.firstinspires.ftc.teamcode.NATS;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/** Shared hardware setup for the NATS turret and its Pedro follower. */
public final class TurretInitializer {
    private TurretInitializer() {}

    public static Follower createFollower(HardwareMap hardwareMap) {
        return Constants.create(hardwareMap);
    }

    public static DcMotorEx initMotor(HardwareMap hardwareMap) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, RobotConfig.TURRET_MOTOR);
        motor.setDirection(RobotConfig.TURRET_MOTOR_REVERSED
                ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        return motor;
    }

    public static long initZeroTicks(DcMotorEx motor, boolean useAutoEndPose) {
        long zeroTicks = useAutoEndPose && PoseStorage.turretZeroTicks != null
                ? PoseStorage.turretZeroTicks : motor.getCurrentPosition();
        PoseStorage.turretZeroTicks = (int) zeroTicks;
        return zeroTicks;
    }

    public static void configureStockPid(DcMotorEx motor) {
        // RUN_TO_POSITION needs a valid target before entering the mode. Hold the current position
        // during init so the motor does not move toward the controller's default target (tick zero).
        motor.setTargetPosition(motor.getCurrentPosition());
        motor.setPower(0);
        motor.setPositionPIDFCoefficients(RobotConfig.TURRET_STOCK_kP);
        pushStockGains(motor);
        motor.setMode(DcMotor.RunMode.RUN_TO_POSITION);
    }

    public static void pushStockGains(DcMotorEx motor) {
        pushStockGains(motor, RobotConfig.TURRET_VELOCITY_kF * VoltageComp.scale());
    }

    public static void pushStockGains(DcMotorEx motor, double velocityF) {
        motor.setVelocityPIDFCoefficients(
                RobotConfig.TURRET_VELOCITY_kP,
                RobotConfig.TURRET_VELOCITY_kI,
                RobotConfig.TURRET_VELOCITY_kD,
                velocityF);
    }

    public static TipDetector initVision(HardwareMap hardwareMap) {
        if (!RobotConfig.VISION_AIM_ENABLED) return null;
        TipDetector detector = new TipDetector();
        detector.init(hardwareMap);
        return detector;
    }
}
