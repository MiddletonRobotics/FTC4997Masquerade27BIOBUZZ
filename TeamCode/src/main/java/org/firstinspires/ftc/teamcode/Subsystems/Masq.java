package org.firstinspires.ftc.teamcode.Subsystems;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Masq {
    public final Drivetrain drivetrain;
    public final Intake intake;
    public final Transfer transfer;
    public final Shooter shooter;
    public final Depollonator depollonator;
    public final Gate gate;
    public final colorSensor colorSensor;
    public final Telemetry telemetry;

    public Masq(HardwareMap hardwareMap, Telemetry telemetry, boolean includeDrivetrain) {
        this.telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry(), PanelsTelemetry.INSTANCE.getFtcTelemetry());
        if (includeDrivetrain) {
            drivetrain = new Drivetrain(hardwareMap, "Drivetrain");
        } else {
            drivetrain = null;
        }
        intake = new Intake(hardwareMap, "Intake");
        transfer = new Transfer(hardwareMap, "Transfer");
        depollonator = new Depollonator(hardwareMap, "depollonator");
        gate = new Gate(hardwareMap, "gate");
        shooter = new Shooter(hardwareMap, "shooter", this.telemetry);
        colorSensor = new colorSensor(hardwareMap, "colorsenser", this.telemetry);
    }

    public Masq(HardwareMap hardwareMap, Telemetry telemetry) {
        this(hardwareMap, telemetry, true);
    }
}
