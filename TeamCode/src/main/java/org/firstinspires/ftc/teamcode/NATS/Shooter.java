package org.firstinspires.ftc.teamcode.NATS;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * Flywheel: bare goBILDA 5000 series motor (28 PPR at the motor shaft, 6000 RPM free speed).
 * 10T motor gear drives 18T flywheel gear (1.8:1 reduction -> ~3333 RPM max at the flywheel).
 * Velocity PIDF / PIDD in FLYWHEEL RPM with voltage-compensated feedforward.
 * Tuneable live via FTC Dashboard under "Shooter" (or "RobotConfig").
 * Hardware name: "shooter".
 */
@Config
public class Shooter {

    // ---- Velocity PIDF / PIDD Gains (Tuneable live in FTC Dashboard under "Shooter") ----
    public static double kP = 0.00241;          // Proportional gain (power per RPM error)
    public static double kI = 0.00000;          // Integral gain
    public static double kD = 0.00003;          // Derivative gain
    public static double kV = 0.00030;          // Feedforward gain (power per RPM, ~1/3333 at 12V)
    public static double kS = 0.00000;          // Static offset power while target > 0
    public static double I_LIMIT_POWER = 0.25;  // Max power contribution from integral term
    public static double NOMINAL_VOLTAGE = 12.0;

    private DcMotorEx motor;
    private double voltage = 12.0;

    private boolean feeding = false;
    private boolean armed = false;       // true once the flywheel has reached its target (so a dip can be told from spin-up)
    private boolean recovering = false;  // true while the dip boost is on
    private double targetRpm = 0;
    private double rpm = 0;
    private double lastRpm = 0;
    private double integral = 0;
    private double lastTime = -1;
    private double inBandSince = -1;
    private double lastPower = 0;

    public void init(HardwareMap hw) {
        motor = hw.get(DcMotorEx.class, "shooter");
        motor.setDirection(RobotConfig.SHOOTER_MOTOR_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        VoltageComp.init(hw);
        voltage = VoltageComp.voltage();
        syncWithRobotConfig();
    }

    private void syncWithRobotConfig() {
        // Keep RobotConfig and Shooter static Dashboard fields in sync
        RobotConfig.SHOOTER_kP = kP;
        RobotConfig.SHOOTER_kI = kI;
        RobotConfig.SHOOTER_kD = kD;
        RobotConfig.SHOOTER_kV = kV;
        RobotConfig.SHOOTER_kS = kS;
        RobotConfig.SHOOTER_I_LIMIT_POWER = I_LIMIT_POWER;
        RobotConfig.SHOOTER_NOMINAL_VOLTAGE = NOMINAL_VOLTAGE;
    }

    /** Flywheel RPM from motor ticks/sec through the 10T:18T gear stage. */
    private double rawRpm() {
        double motorRpm = motor.getVelocity() / RobotConfig.SHOOTER_MOTOR_TICKS_PER_REV * 60.0;
        double rpm = motorRpm * (RobotConfig.SHOOTER_MOTOR_TEETH / RobotConfig.SHOOTER_FLYWHEEL_TEETH);
        return RobotConfig.SHOOTER_ENCODER_REVERSED ? -rpm : rpm;
    }

    public void setTargetRpm(double rpm) {
        if (rpm <= 0) integral = 0;
        if (Math.abs(rpm - targetRpm) > 150) { armed = false; recovering = false; } // a real target change, not a nudge
        targetRpm = Math.max(0, rpm);
    }

    /** Tell the shooter pollen is being fed, so it fights the RPM drop. Call every loop before update(). */
    public void setFeeding(boolean feeding) { this.feeding = feeding; }

    public boolean isRecovering() { return recovering; }

    public double getTargetRpm() { return targetRpm; }
    public double getRpm() { return rpm; }
    public double getPower() { return lastPower; }
    public double getVoltage() { return voltage; }

    public boolean atSpeed() {
        return targetRpm > 0 && inBandSince >= 0
                && (System.nanoTime() / 1e9 - inBandSince) >= RobotConfig.SHOOTER_AT_SPEED_HOLD_SEC;
    }

    /** Run the velocity controller once. Call every loop. */
    public void update() {
        double now = System.nanoTime() / 1e9;
        voltage = VoltageComp.voltage();
        rpm = RobotConfig.SHOOTER_VELOCITY_FILTER * rpm + (1 - RobotConfig.SHOOTER_VELOCITY_FILTER) * rawRpm();

        double dt = (lastTime < 0) ? 0 : now - lastTime;
        lastTime = now;

        syncWithRobotConfig();

        if (targetRpm <= 0) {
            feeding = false;
            armed = false;
            recovering = false;
            if (lastPower != 0) {
                lastPower = 0;
                motor.setPower(0);
            }
            inBandSince = -1;
            lastRpm = rpm;
            integral = 0;
            return;
        }

        double error = targetRpm - rpm;

        double derivative = 0;
        // Dip detection: armed once at the target; the first drop of RobotConfig.SHOOTER_DIP_THRESHOLD_RPM or more starts the boost.
        if (Math.abs(error) <= RobotConfig.SHOOTER_AT_SPEED_TOLERANCE_RPM) armed = true;
        if (!recovering && armed && error >= RobotConfig.SHOOTER_DIP_THRESHOLD_RPM) recovering = true;
        if (recovering && error <= RobotConfig.SHOOTER_RECOVERY_END_RPM) recovering = false;

        if (dt > 1e-4 && !recovering) { // integral & derivative (derivative on measurement to avoid kick)
            integral += error * dt;
            derivative = (rpm - lastRpm) / dt;
        }
        lastRpm = rpm;

        if (kI > 1e-12) {
            double limit = I_LIMIT_POWER / kI;
            integral = Range.clip(integral, -limit, limit);
        } else {
            integral = 0;
        }

        double voltageScale = RobotConfig.SHOOTER_VOLTAGE_COMP_ENABLED
                ? 1.0 + RobotConfig.SHOOTER_VOLTAGE_COMP_STRENGTH * (NOMINAL_VOLTAGE / voltage - 1.0)
                : 1.0;
        double feedforward = (kS + kV * targetRpm) * voltageScale;
        double p = feeding ? kP * RobotConfig.SHOOTER_FEED_KP_MULT : kP;
        double boost = feeding ? RobotConfig.SHOOTER_FEED_BOOST_POWER : 0.0;
        if (recovering) boost += RobotConfig.SHOOTER_RECOVERY_BOOST_POWER;
        double out = feedforward + boost + p * error + kI * integral - kD * derivative;
        out = Range.clip(out, 0, 1);

        // Directly apply updated motor power on every PID update loop
        lastPower = out;
        motor.setPower(out);

        if (Math.abs(error) <= RobotConfig.SHOOTER_AT_SPEED_TOLERANCE_RPM) {
            if (inBandSince < 0) inBandSince = now;
        } else {
            inBandSince = -1;
        }
    }

    public void stop() {
        targetRpm = 0;
        if (lastPower != 0) {
            lastPower = 0;
            motor.setPower(0);
        }
    }
}
