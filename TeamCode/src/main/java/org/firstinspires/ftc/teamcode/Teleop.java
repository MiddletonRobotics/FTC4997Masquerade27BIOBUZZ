package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;

import org.firstinspires.ftc.teamcode.Controls;
import org.firstinspires.ftc.teamcode.subsystems.Depollonator;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.colorSensor;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@TeleOp(name = "Teleop")
public class Teleop extends CommandOpMode {

    private GamepadEx driver1;
    private GamepadEx driver2;

    @Override
    public void initialize() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry(), PanelsTelemetry.INSTANCE.getFtcTelemetry());
        Drivetrain drivetrain = new Drivetrain(hardwareMap, "Drivetrain");
        Intake intake = new Intake(hardwareMap, "Intake");
        Transfer transfer = new Transfer(hardwareMap, "Transfer");
        Depollonator depollonator = new Depollonator(hardwareMap, "depollonator");
        Gate gate = new Gate(hardwareMap, "gate");
        Shooter shooter = new Shooter(hardwareMap, telemetry);
        colorSensor sensor = new colorSensor(hardwareMap, "colorsenser", telemetry);
        driver1 = new GamepadEx(gamepad1);
        driver2 = new GamepadEx(gamepad2);

        Controls bindings = new Controls(driver1, driver2,
                drivetrain, intake, transfer, shooter, depollonator, gate, sensor, telemetry);
        bindings.controlMap();
        bindings.configureDefaultCommands();
    }

    
    @Override
    public void run() {
        super.run();
        telemetry.update();
    }
}