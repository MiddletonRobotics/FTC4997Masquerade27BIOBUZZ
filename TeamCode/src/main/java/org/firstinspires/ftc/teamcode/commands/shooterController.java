package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Controls;
import org.firstinspires.ftc.teamcode.subsystems.Masq;

@Config
@Configurable
public class shooterController extends CommandBase {
    // Set both to 100 to match the old version exactly
    public static double GATE_OPEN_TOLERANCE_RPM = 100.0;
    public static double GATE_CLOSE_TOLERANCE_RPM = 150.0;  // hysteresis: stops gate chatter

    private final Masq robot;
    private final GamepadEx driver2;
    private final Controls controls;
    private boolean gateOpen = false;

    public shooterController(Masq robot, GamepadEx driver1, GamepadEx driver2, Controls controls) {
        this.robot = robot;
        this.driver2 = driver2;
        this.controls = controls;
        addRequirements(robot.shooter);
    }

    private void shootAt(double rpm) {
        robot.shooter.setVelocity(rpm);
        double tol = gateOpen ? GATE_CLOSE_TOLERANCE_RPM : GATE_OPEN_TOLERANCE_RPM;
        gateOpen = robot.shooter.isSpeedStable(rpm, tol);
        if (gateOpen) robot.gate.open(); else robot.gate.close();
    }

    @Override
    public void execute() {
        boolean left = driver2.getButton(GamepadKeys.Button.LEFT_BUMPER);
        boolean right = driver2.getButton(GamepadKeys.Button.RIGHT_BUMPER);

        if (left) {
            shootAt(controls.getShooterRpmNectar());     // 3350
        } else if (right) {
            shootAt(controls.getShooterRpmPollon());     // 2200
        } else {
            gateOpen = false;
            robot.gate.close();
            robot.shooter.set(0);
        }
    }
}