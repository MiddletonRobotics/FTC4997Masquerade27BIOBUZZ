package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Masq;

/**
 * Holds the flywheel at rpm every loop (Shooter.setVelocity must be called continuously).
 * The gate is only open while both flywheel motors are within AT_SPEED_TOLERANCE_RPM of the
 * target, so each shot waits for the wheel to recover. Intake + transfer start the first time the
 * wheel is at speed, and the command finishes feedMs after that. When it ends or is interrupted,
 * it closes the gate and stops everything.
 */
@Config
@Configurable
public class ShootCommand extends CommandBase {
    public static double AT_SPEED_TOLERANCE_RPM = 100.0;

    private final Masq robot;
    private final double rpm;
    private final double feedMs;

    private final ElapsedTime feedTimer = new ElapsedTime();
    private boolean feeding = false;

    public ShootCommand(Masq robot, double rpm, double feedMs) {
        this.robot = robot;
        this.rpm = rpm;
        this.feedMs = feedMs;
        addRequirements(robot.shooter, robot.intake, robot.transfer);
    }

    @Override
    public void initialize() {
        feeding = false;
        robot.gate.close();
    }

    @Override
    public void execute() {
        robot.shooter.setVelocity(rpm);

        boolean atSpeed = robot.shooter.isSpeedStable(rpm, AT_SPEED_TOLERANCE_RPM);
        if (atSpeed) {
            robot.gate.open();
            if (!feeding) {
                feeding = true;
                robot.intake.setIntake(1.0);
                robot.transfer.setTransfer(1.0);
                feedTimer.reset();
            }
        } else {
            robot.gate.close();
        }
    }

    @Override
    public boolean isFinished() {
        return feeding && feedTimer.milliseconds() >= feedMs;
    }

    @Override
    public void end(boolean interrupted) {
        robot.gate.close();
        robot.shooter.set(0);
        robot.intake.setIntake(0);
        robot.transfer.setTransfer(0);
    }
}
