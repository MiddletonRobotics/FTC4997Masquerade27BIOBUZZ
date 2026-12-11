package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;

import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
@Configurable
public class Shooter extends SubsystemBase {
    // goBILDA 6000 RPM (bare) motor: 28 encoder ticks per motor revolution
    private static final double TICKS_PER_REV = 28.0;

    // PIDF and KV values -- PLACEHOLDERS, tune on the robot
    public static double kp = 0.0;
    // Our own integral (SolversLib's clamps its sum to +-1 tick*s, too small to matter).
    // It shifts the setpoint by a bias that grows at ki * error RPM per second, only while the
    // error is inside I_ZONE_RPM (no windup during spin-up), clamped to +-I_MAX_RPM.
    public static double ki = 0.0;
    public static double I_ZONE_RPM = 300.0;
    public static double I_MAX_RPM = 400.0;
    public static double kd = 0.0;
    public static double ks = 0.0;
    public static double kv = 1.0;

    public static double nominalVoltage = 13.0;
    public static double voltageReadIntervalMs = 500.0;

    private final MotorEx shooter_left;
    private final MotorEx shooter_right;
    private final VoltageSensor voltageSensor;
    private final Telemetry telemetry;

    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double cachedVoltage;

    private final ElapsedTime integralTimer = new ElapsedTime();
    private double targetRpm = 0.0;
    private double integralBiasRpm = 0.0;
    // Integral only runs after the flywheel has reached the target once since starting, so it can't
    // wind up during spin-up and overshoot
    private boolean reachedTarget = false;

    public Shooter(final HardwareMap hMap, Telemetry telemetry) {
        shooter_left = new MotorEx(hMap, "shooter_left", Motor.GoBILDA.BARE);
        shooter_right = new MotorEx(hMap, "shooter_right", Motor.GoBILDA.BARE);
        voltageSensor = hMap.voltageSensor.iterator().next();
        cachedVoltage = voltageSensor.getVoltage();
        voltageTimer.reset();
        this.telemetry = telemetry;

        shooter_left.setInverted(true);
        shooter_left.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
        shooter_right.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);

        shooter_left.setRunMode(Motor.RunMode.VelocityControl);
        shooter_right.setRunMode(Motor.RunMode.VelocityControl);
        // SolversLib defaults to 0.9: the velocity loop would target 90% of the RPM passed to
        // setVelocity
        shooter_left.setBuffer(1.0);
        shooter_right.setBuffer(1.0);

        setVeloCoefficients(kp, 0.0, kd);
        setFeedforwardCoefficients(ks, kv);
    }

    @Override
    public void periodic() {
        setVeloCoefficients(kp, 0.0, kd);
        setFeedforwardCoefficients(ks, kv);

        double dt = Math.min(integralTimer.seconds(), 0.1);
        integralTimer.reset();
        double error = targetRpm - getRPM();
        if (targetRpm > 0 && error <= 0) {
            reachedTarget = true;
        }
        if (targetRpm > 0 && ki > 0 && reachedTarget && Math.abs(error) < I_ZONE_RPM) {
            integralBiasRpm += ki * error * dt;
            integralBiasRpm = Math.max(-I_MAX_RPM, Math.min(I_MAX_RPM, integralBiasRpm));
        } else if (targetRpm <= 0 || ki <= 0) {
            integralBiasRpm = 0.0;
        }

        telemetry.addData("Shooter Target RPM", targetRpm);
        telemetry.addData("Shooter Left RPM", getLeftRPM());
        telemetry.addData("Shooter Right RPM", getRightRPM());
        telemetry.addData("Shooter I bias RPM", "%.0f", integralBiasRpm);
    }

    /**
     * rpm is the real target; the integral bias is added on top internally.
     * The library only runs its velocity loop when this is called, so call it every loop
     * (e.g. from a command's execute()), not once.
     */
    public void setVelocity(double rpm) {
        if (rpm <= 0) {
            set(0);
            return;
        }
        if (rpm != targetRpm) {
            reachedTarget = false;
        }
        targetRpm = rpm;
        double tps = rpmToTicksPerSecond(rpm + integralBiasRpm);
        shooter_left.setVelocity(tps);
        shooter_right.setVelocity(tps);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getIntegralBiasRpm() {
        return integralBiasRpm;
    }

    /** Average of both flywheel motors. */
    public double getRPM() {
        return (getLeftRPM() + getRightRPM()) / 2.0;
    }

    public double getLeftRPM() {
        return ticksPerSecondToRpm(shooter_left.getCorrectedVelocity());
    }

    public double getRightRPM() {
        return ticksPerSecondToRpm(shooter_right.getCorrectedVelocity());
    }

    public boolean isSpeedStable(double requiredRpm, double toleranceRpm) {
        if (requiredRpm <= 0) return false;
        return Math.abs(getLeftRPM() - requiredRpm) <= toleranceRpm
                && Math.abs(getRightRPM() - requiredRpm) <= toleranceRpm;
    }

    /** Open-loop power (0 = coast). Cancels any velocity target. */
    public void set(double power) {
        targetRpm = 0.0;
        integralBiasRpm = 0.0;
        reachedTarget = false;
        shooter_left.setRunMode(Motor.RunMode.RawPower);
        shooter_right.setRunMode(Motor.RunMode.RawPower);
        shooter_left.set(power);
        shooter_right.set(power);
        shooter_left.setRunMode(Motor.RunMode.VelocityControl);
        shooter_right.setRunMode(Motor.RunMode.VelocityControl);
    }

    public void setVeloCoefficients(double kp, double ki, double kd) {
        shooter_left.setVeloCoefficients(kp, ki, kd);
        shooter_right.setVeloCoefficients(kp, ki, kd);
    }

    public void setFeedforwardCoefficients(double ks, double kv) {
        double currentVoltage = getVoltage();
        double voltageScale =
                (currentVoltage > 0 && nominalVoltage > 0) ? (nominalVoltage / currentVoltage) : 1.0;
        // both are motor voltages, so both scale
        shooter_left.setFeedforwardCoefficients(ks * voltageScale, kv * voltageScale);
        shooter_right.setFeedforwardCoefficients(ks * voltageScale, kv * voltageScale);
    }

    public double getVoltage() {
        if (voltageTimer.milliseconds() >= voltageReadIntervalMs) {
            cachedVoltage = voltageSensor.getVoltage();
            voltageTimer.reset();
        }
        return cachedVoltage;
    }

    public static double rpmToTicksPerSecond(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    public static double ticksPerSecondToRpm(double tps) {
        return tps * 60.0 / TICKS_PER_REV;
    }
}
