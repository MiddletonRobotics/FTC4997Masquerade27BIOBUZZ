package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import org.firstinspires.ftc.robotcore.external.Telemetry;

@Config
@Configurable
public class Shooter extends SubsystemBase {
    private final MotorEx shooter_left;
    private final MotorEx shooter_right;
    private final Telemetry telemetry;

    public static double ki = 5.0;
    public static double I_ZONE_RPM = 300.0;
    public static double I_MAX_RPM = 400.0;

    private final ElapsedTime integralTimer = new ElapsedTime();
    private double targetRpm = 0;
    private double integralBiasRpm = 0.0;

    public Shooter(final HardwareMap hMap, final String name, Telemetry telemetry) {
        shooter_left = new MotorEx(hMap, "shooter_left", Motor.GoBILDA.BARE);
        shooter_right = new MotorEx(hMap, "shooter_right", Motor.GoBILDA.BARE);

        shooter_left.setInverted(true);

        shooter_left.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);
        shooter_right.setZeroPowerBehavior(Motor.ZeroPowerBehavior.BRAKE);

        this.telemetry = telemetry;
    }
    @Config
    @Configurable
    public static class Profile {
        public double rpm;
        public double kPL, kDL, kSL, kVL;
        public double kPR, kDR, kSR, kVR;

        public Profile(double rpm,
                       double kPL, double kDL, double kSL, double kVL,
                       double kPR, double kDR, double kSR, double kVR) {
            this.rpm = rpm;
            this.kPL = kPL;
            this.kDL = kDL;
            this.kSL = kSL;
            this.kVL = kVL;
            this.kPR = kPR;
            this.kDR = kDR;
            this.kSR = kSR;
            this.kVR = kVR;
        }
    }

    public static Profile[] tuningValues = {
            new Profile(1150,  0, 0, 0, 1.55,  0, 0, 0, 1.55),
            new Profile(2200,  4, 0.4, 0, 1.5,  2, 0.4, 0, 1.5),
            new Profile(1350,  0, 0, 0, 1.55,  0, 0, 0, 1.55),

            new Profile(1400,  0, 0, 0, 1.55,  0, 0, 0, 1.55),
            new Profile(3350,  5, 0.2, 0, 1.775,  5, 0.2, 0, 1.775),
            new Profile(1600,  0, 0, 0, 1.55,  0, 0, 0, 1.55),
    };


    public void shooterspeedup () {

    }
    public void setVelocity(double rpm) {
        if (targetRpm != rpm) {
            targetRpm = rpm;
            integralBiasRpm = 0.0;
            integralTimer.reset();
        }
        shooter_left.setRunMode(Motor.RunMode.VelocityControl);
        shooter_right.setRunMode(Motor.RunMode.VelocityControl);
        targetRpm = rpm;
    }

    public void periodic() {
        if (targetRpm != 0) {
            Profile shootercoeff = null;
            for (Profile eachprofile : tuningValues) if (eachprofile.rpm == targetRpm) shootercoeff = eachprofile;
            if (shootercoeff == null) { shootercoeff = tuningValues[0]; }

            shooter_left.setRunMode(Motor.RunMode.VelocityControl);
            shooter_right.setRunMode(Motor.RunMode.VelocityControl);
            shooter_left.setVeloCoefficients(shootercoeff.kPL, 0.0, shootercoeff.kDL);
            shooter_right.setVeloCoefficients(shootercoeff.kPR, 0.0, shootercoeff.kDR);
            shooter_left.setFeedforwardCoefficients(shootercoeff.kSL, shootercoeff.kVL);
            shooter_right.setFeedforwardCoefficients(shootercoeff.kSR, shootercoeff.kVR);

            double dt = Math.min(integralTimer.seconds(), 0.1);
            integralTimer.reset();
            double currentRpm = (getCurrentLeftRpm() + getCurrentRightRpm()) / 2.0;
            double error = targetRpm - currentRpm;
            if (targetRpm > 0 && ki > 0 && Math.abs(error) < I_ZONE_RPM) {
                integralBiasRpm += ki * error * dt;
                integralBiasRpm = Math.max(-I_MAX_RPM, Math.min(I_MAX_RPM, integralBiasRpm));
            } else if (targetRpm <= 0 || ki <= 0) {
                integralBiasRpm = 0.0;
            }

            double effectiveRpm = targetRpm + integralBiasRpm;
            double tps = effectiveRpm * shooter_right.getCPR() / 60.0;
            double currentrightrpm = shooter_right.getCorrectedVelocity()*60/shooter_right.getCPR();
            double currentleftrpm = shooter_left.getCorrectedVelocity()*60/shooter_left.getCPR();
            double currentpowerleft = shooter_left.get();
            double currentpowerright = shooter_right.get();

            shooter_left.setVelocity(tps);
            shooter_right.setVelocity(tps);
            telemetry.addData("current right rpm", currentrightrpm);
            telemetry.addData("current left rpm", currentleftrpm);
            telemetry.addData("targetrpm", targetRpm);
            telemetry.addData("Shooter I bias RPM", "%.0f", integralBiasRpm);
        } else {
            integralBiasRpm = 0.0;
        }
    }


    public double getTargetRpm() {
        return targetRpm;
    }

    public double getCurrentLeftRpm() {
        return shooter_left.getCorrectedVelocity() * 60.0 / shooter_left.getCPR();
    }

    public double getCurrentRightRpm() {
        return shooter_right.getCorrectedVelocity() * 60.0 / shooter_right.getCPR();
    }

    public boolean isSpeedStable(double requiredRpm, double toleranceRpm) {
        if (requiredRpm <= 0) return false;
        double leftDiff = Math.abs(getCurrentLeftRpm() - requiredRpm);
        double rightDiff = Math.abs(getCurrentRightRpm() - requiredRpm);
        return leftDiff <= toleranceRpm && rightDiff <= toleranceRpm;
    }

    public void stop() {
        targetRpm = 0;
        integralBiasRpm = 0.0;
        shooter_left.setRunMode(Motor.RunMode.RawPower);
        shooter_right.setRunMode(Motor.RunMode.RawPower);

        shooter_left.set(0);
        shooter_right.set(0);
    }

}
