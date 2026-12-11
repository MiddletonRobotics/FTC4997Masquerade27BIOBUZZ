package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;

import com.seattlesolvers.solverslib.command.button.Trigger;

import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.commands.drivetraincontroller;
import org.firstinspires.ftc.teamcode.commands.shooterController;
import org.firstinspires.ftc.teamcode.subsystems.Masq;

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
    private final GamepadEx driver1;
    private final GamepadEx driver2;
    private final Masq robot;

    private final Trigger intake;
    private final Trigger outtake;
    private final Trigger transferin;
    private final Trigger transferout;

    private final Trigger depollonate;
    private final boolean colorsensor = true;

    private static double shooter_rpm_pollon = 2200;
    private static double shooter_rpm_nectar = 3350;

    private final Trigger shooterspeedup;
    private final Trigger shooterspeeddown;

    public Controls(GamepadEx driver1, GamepadEx driver2, Masq robot) {
        this.driver1 = driver1;
        this.driver2 = driver2;
        this.robot = robot;

        intake = new Trigger(() -> driver1.getButton(GamepadKeys.Button.RIGHT_BUMPER));
        outtake = new Trigger(() -> driver1.getButton(GamepadKeys.Button.LEFT_BUMPER));
        transferin = new Trigger(() -> driver2.getButton(GamepadKeys.Button.CROSS));
        transferout = new Trigger(() -> driver2.getButton(GamepadKeys.Button.TRIANGLE));
        depollonate = new Trigger(() -> driver2.getButton(GamepadKeys.Button.DPAD_LEFT));
        shooterspeedup = new Trigger(()-> driver2.getButton(GamepadKeys.Button.DPAD_UP));
        shooterspeeddown = new Trigger(()-> driver2.getButton(GamepadKeys.Button.DPAD_DOWN));
    }

    public double getShooterRpmPollon() {
        return shooter_rpm_pollon;
    }

    public double getShooterRpmNectar() {
        return shooter_rpm_nectar;
    }

    public void ControlMap() {
        depollonate.whenActive(new InstantCommand(() -> robot.depollonator.toggle()));
        shooterspeedup.whenActive(new InstantCommand(()-> shooter_rpm_nectar = 1.1*shooter_rpm_nectar)
                .alongWith(new InstantCommand(()-> shooter_rpm_pollon = 1.1*shooter_rpm_pollon)));
        shooterspeeddown.whenActive(new InstantCommand(()-> shooter_rpm_pollon = 0.9*shooter_rpm_pollon)
                .alongWith(new InstantCommand(()->shooter_rpm_nectar = 0.9*shooter_rpm_nectar)));
        intake.whileActiveContinuous(new StartEndCommand(
                ()-> robot.intake.setIntake(1),
                ()-> robot.intake.setIntake(0),
                robot.intake
        ));
        outtake.whileActiveContinuous(new StartEndCommand(
                ()-> robot.intake.setIntake(-1),
                ()-> robot.intake.setIntake(0),
                robot.intake
        ));
        transferin.whileActiveContinuous(new StartEndCommand(
                ()-> robot.transfer.setTransfer(1),
                ()-> robot.transfer.setTransfer(0),
                robot.transfer
        ));
        transferout.whileActiveContinuous(new StartEndCommand(
                ()-> robot.transfer.setTransfer(-1),
                ()-> robot.transfer.setTransfer(0),
                robot.transfer
        ));

    }
    public void configureDefaultCommands () {
        robot.drivetrain.setDefaultCommand(new drivetraincontroller(
                robot.drivetrain,
                () -> driver1.getLeftY(),
                () -> driver1.getRightX(),
                () -> driver1.getLeftX()
        ));
        robot.shooter.setDefaultCommand(new shooterController(
                robot, driver1, driver2, this
        ));
    }
}



