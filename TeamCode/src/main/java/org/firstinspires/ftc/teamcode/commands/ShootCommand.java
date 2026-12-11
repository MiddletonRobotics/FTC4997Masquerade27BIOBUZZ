package org.firstinspires.ftc.teamcode.commands;

import com.acmerobotics.dashboard.config.Config;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

/**
 * Holds the flywheel at rpm every loop (Shooter.setVelocity must be called continuously).
 * The gate is only open while both flywheel motors are within AT_SPEED_TOLERANCE_RPM of the
 * target, so each shot waits for the wheel to recover. Intake + transfer start the first time the
 * wheel is at speed, and the command finishes feedMs after that. When it ends or is interrupted,
 * it closes the gate and stops everything.
 * If the wheel never gets to speed within SPINUP_TIMEOUT_MS, the command gives up without
 * shooting so the rest of the auto still runs.
 */
@Config
@Configurable
public class ShootCommand extends CommandBase {
    public static double AT_SPEED_TOLERANCE_RPM = 50.0;
    public static double SPINUP_TIMEOUT_MS = 3000.0;

    private final Shooter shooter;
    private final Gate gate;
    private final Intake intake;
    private final Transfer transfer;
    private final double rpm;
    private final double feedMs;

    private final ElapsedTime spinupTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private boolean feeding = false;

    public ShootCommand(Shooter shooter, Gate gate, Intake intake, Transfer transfer, double rpm, double feedMs) {
        this.shooter = shooter;
        this.gate = gate;
        this.intake = intake;
        this.transfer = transfer;
        this.rpm = rpm;
        this.feedMs = feedMs;
        addRequirements(shooter, intake, transfer);
    }

    @Override
    public void initialize() {
        feeding = false;
        spinupTimer.reset();
        gate.close();
    }

    @Override
    public void execute() {
        shooter.setVelocity(rpm);

        boolean atSpeed = shooter.isSpeedStable(rpm, AT_SPEED_TOLERANCE_RPM);
        if (atSpeed) {
            gate.open();
            if (!feeding) {
                feeding = true;
                intake.setIntake(1.0);
                transfer.setTransfer(1.0);
                feedTimer.reset();
            }
        } else {
            gate.close();
        }
    }

    @Override
    public boolean isFinished() {
        if (!feeding) {
            return spinupTimer.milliseconds() >= SPINUP_TIMEOUT_MS;
        }
        return feedTimer.milliseconds() >= feedMs;
    }

    @Override
    public void end(boolean interrupted) {
        gate.close();
        shooter.set(0);
        intake.setIntake(0);
        transfer.setTransfer(0);
    }
}
