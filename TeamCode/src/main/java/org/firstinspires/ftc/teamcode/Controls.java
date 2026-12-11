package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.commands.DrivetrainController;
import org.firstinspires.ftc.teamcode.commands.ShooterController;
import org.firstinspires.ftc.teamcode.subsystems.Depollonator;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.colorSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/*
Wiring:

Control Hub:
Motors:
0: lf
1: rf
2: lr
3: rr

Servos:
5: depollonator
0: shootblocker

Expansion Hub:
Motors:
0: intake
1: transfer
2: shooterOne
3: shooterTwo

 */

@Config
@Configurable
public class Controls {
    // constants
    private static double shooter_rpm_pollon = 2200;
    private static double shooter_rpm_nectar = 3350;
    private static final boolean COLOR_SENSOR_ENABLED = true;

    private final GamepadEx driver1;
    private final GamepadEx driver2;
    private final Drivetrain drivetrain;
    private final Intake intake;
    private final Transfer transfer;
    private final Shooter shooter;
    private final Depollonator depollonator;
    private final Gate gate;
    private final colorSensor sensor;
    private final Telemetry telemetry;

    // DRIVER 1
    // Intake
    private final GamepadButton intakeIn;
    private final GamepadButton intakeOut;

    // DRIVER 2
    // Transfer
    private final GamepadButton transferIn;
    private final GamepadButton transferOut;

    // depollonate
    private final GamepadButton depollonateToggle;

    // shooter
    private final GamepadButton gateToggle;
    private final GamepadButton shooterSpeedUp;
    private final GamepadButton shooterSpeedDown;

    // MISC
    private final Trigger colorSensorActive;

    public Controls(GamepadEx driver1, GamepadEx driver2,
                    Drivetrain drivetrain, Intake intake, Transfer transfer, Shooter shooter,
                    Depollonator depollonator, Gate gate, colorSensor sensor, Telemetry telemetry) {
        this.driver1 = driver1;
        this.driver2 = driver2;
        this.drivetrain = drivetrain;
        this.intake = intake;
        this.transfer = transfer;
        this.shooter = shooter;
        this.depollonator = depollonator;
        this.gate = gate;
        this.sensor = sensor;
        this.telemetry = telemetry;

        // DRIVER 1
        // intake
        intakeIn = new GamepadButton(driver1, GamepadKeys.Button.RIGHT_BUMPER);
        intakeOut = new GamepadButton(driver1, GamepadKeys.Button.LEFT_BUMPER);

        // DRIVER 2
        // transfer
        transferIn = new GamepadButton(driver2, GamepadKeys.Button.CROSS);
        transferOut = new GamepadButton(driver2, GamepadKeys.Button.TRIANGLE);

        // depollonate
        depollonateToggle = new GamepadButton(driver2, GamepadKeys.Button.DPAD_LEFT);

        // shooter
        gateToggle = new GamepadButton(driver2, GamepadKeys.Button.DPAD_RIGHT);
        shooterSpeedUp = new GamepadButton(driver2, GamepadKeys.Button.DPAD_UP);
        shooterSpeedDown = new GamepadButton(driver2, GamepadKeys.Button.DPAD_DOWN);

        // MISC
        colorSensorActive = new Trigger(() -> COLOR_SENSOR_ENABLED);
    }

    public double getShooterRpmPollon() {
        return shooter_rpm_pollon;
    }

    public double getShooterRpmNectar() {
        return shooter_rpm_nectar;
    }

    public void controlMap() {
        // DRIVER 1
        // intake
        intakeIn.whileActiveContinuous(new StartEndCommand(
                () -> intake.setIntake(1),
                () -> intake.setIntake(0),
                intake
        ));
        intakeOut.whileActiveContinuous(new StartEndCommand(
                () -> intake.setIntake(-1),
                () -> intake.setIntake(0),
                intake
        ));

        // DRIVER 2
        // transfer
        transferIn.whileActiveContinuous(new StartEndCommand(
                () -> transfer.setTransfer(1),
                () -> transfer.setTransfer(0),
                transfer
        ));
        transferOut.whileActiveContinuous(new StartEndCommand(
                () -> transfer.setTransfer(-1),
                () -> transfer.setTransfer(0),
                transfer
        ));

        // depollonate
        depollonateToggle.whenPressed(new InstantCommand(depollonator::toggle));

        // shooter
        gateToggle.whenPressed(new InstantCommand(gate::toggle));
        /*
        shooterSpeedUp.whenPressed(new InstantCommand(() -> {
            shooter_rpm_nectar += 100;
            shooter_rpm_pollon += 100;
        }));
        shooterSpeedDown.whenPressed(new InstantCommand(() -> {
            shooter_rpm_nectar -= 100;
            shooter_rpm_pollon -= 100;
        }));
        */

        // MISC
        colorSensorActive.whileActiveContinuous(new RunCommand(sensor::detectColor));
    }

    public void configureDefaultCommands() {
        drivetrain.setDefaultCommand(new DrivetrainController(
                drivetrain,
                () -> driver1.getLeftY(),
                () -> driver1.getRightX(),
                () -> driver1.getLeftX()
        ));
        shooter.setDefaultCommand(new ShooterController(
                shooter, transfer, gate, sensor, telemetry, driver1, driver2, this
        ));
    }
}
