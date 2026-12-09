package org.firstinspires.ftc.teamcode.Subsystems;


import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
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
        public double kPL, kIL, kDL, kSL, kVL;
        public double kPR, kIR, kDR, kSR, kVR;

        public Profile(double rpm,
                       double kPL, double kIL, double kDL, double kSL, double kVL,
                       double kPR, double kIR, double kDR, double kSR, double kVR) {
            this.rpm = rpm;
            this.kPL = kPL;
            this.kIL = kIL;
            this.kDL = kDL;
            this.kSL = kSL;
            this.kVL = kVL;
            this.kPR = kPR;
            this.kIR = kIR;
            this.kDR = kDR;
            this.kSR = kSR;
            this.kVR = kVR;
        }
    }

    public static Profile[] tuningValues = {
            new Profile(1150,  0, 0, 0, 0, 1.55, 0, 0, 0, 0, 1.55),
            new Profile(1250,  0.5, 0, 0.1, 0, 2.2, 0.5, 0, 0.1, 0, 2.2),
            new Profile(1350,  0, 0, 0, 0, 1.55, 0, 0, 0, 0, 1.55),

            new Profile(1400,  0, 0, 0, 0, 1.55, 0, 0, 0, 0, 1.55),
            new Profile(1500,  0.5, 0, 0.1, 0, 2.2, 0.5, 0, 0.1, 0, 2.2),
            new Profile(1600,  0, 0, 0, 0, 1.55, 0, 0, 0, 0, 1.55),
    };
    private double targetRpm = 0;


    public void shooterspeedup () {

    }
    public void setVelocity(double rpm) {
        Profile shootercoeff = null;
        for (Profile eachprofile : tuningValues) if (eachprofile.rpm == rpm) shootercoeff = eachprofile;
        if (shootercoeff==null){shootercoeff=tuningValues[0];}
        shooter_left.setRunMode(Motor.RunMode.VelocityControl);
        shooter_right.setRunMode(Motor.RunMode.VelocityControl);
        shooter_left.setVeloCoefficients(shootercoeff.kPL, shootercoeff.kIL, shootercoeff.kDL);
        shooter_right.setVeloCoefficients(shootercoeff.kPR, shootercoeff.kIR, shootercoeff.kDR);
        shooter_left.setFeedforwardCoefficients(shootercoeff.kSL, shootercoeff.kVL);
        shooter_right.setFeedforwardCoefficients(shootercoeff.kSR, shootercoeff.kVR);
        targetRpm = rpm;
    }

    public void periodic() {
        if (targetRpm != 0) {
            shooter_left.setRunMode(Motor.RunMode.VelocityControl);
            shooter_right.setRunMode(Motor.RunMode.VelocityControl);
            double tps = targetRpm * shooter_right.getCPR() / 60.0;
            double currentrightrpm = shooter_right.getCorrectedVelocity()*60/shooter_right.getCPR();
            double currentleftrpm = shooter_left.getCorrectedVelocity()*60/shooter_left.getCPR();
            double currentpowerleft = shooter_left.get();
            double currentpowerright = shooter_right.get();

            shooter_left.setVelocity(tps);
            shooter_right.setVelocity(tps);
            telemetry.addData("raw vel right", shooter_right.getVelocity());
            telemetry.addData("current right rpm", currentrightrpm);
            telemetry.addData("current left rpm", currentleftrpm);
            telemetry.addData("current power left", currentpowerleft);
            telemetry.addData("current power right", currentpowerright);
            telemetry.addData("targetrpm", targetRpm);
        }}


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
        shooter_left.setRunMode(Motor.RunMode.RawPower);
        shooter_right.setRunMode(Motor.RunMode.RawPower);

        shooter_left.set(0);
        shooter_right.set(0);
    }

}
