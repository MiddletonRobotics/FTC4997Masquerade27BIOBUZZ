package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Controls;
import org.firstinspires.ftc.teamcode.subsystems.Gate;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.colorSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.LinkedList;

public class ShooterController extends CommandBase {
    private final Shooter shooter;
    private final Transfer transfer;
    private final Gate gate;
    private final colorSensor sensor;
    private final Telemetry telemetry;
    private final GamepadEx driver1;
    private final GamepadEx driver2;
    private final Controls controls;

    private final LinkedList<Character> queue = new LinkedList<>();
    private colorSensor.ElementType lastDetectedType = colorSensor.ElementType.NONE;
    private colorSensor.ElementType pendingDetectedType = colorSensor.ElementType.NONE;
    private int confirmationCount = 0;
    private static final int CONFIRM_FRAMES = 1;

    private int sameColorCounter = 0;
    private static final int SAME_COLOR_THRESHOLD = 8;
    private boolean lastSquareState = false;

    public ShooterController(Shooter shooter, Transfer transfer, Gate gate, colorSensor sensor, Telemetry telemetry,
                             GamepadEx driver1, GamepadEx driver2, Controls controls) {
        this.shooter = shooter;
        this.transfer = transfer;
        this.gate = gate;
        this.sensor = sensor;
        this.telemetry = telemetry;
        this.driver1 = driver1;
        this.driver2 = driver2;
        this.controls = controls;

        // Preload queue with 4 pollon ('p') for start of game / autonomous
        queue.add('p');
        queue.add('p');
        queue.add('p');
        queue.add('p');

        addRequirements(shooter);
    }

    public void popQueue() {
        if (!queue.isEmpty()) {
            char firstelement = queue.getFirst();
            while (!queue.isEmpty() && queue.getFirst() == firstelement) {
                queue.removeFirst();
            }
            // UNCOMMENT WHEN SHOOTER IS TUNED:
            // gate.close();
            if (queue.isEmpty()) {
                shooter.set(0);
            }
        }
    }

    @Override
    public void execute() {
        colorSensor.ElementType currentDetected = sensor.getDetectedType();

        // 1-frame confirmation filter to catch fast-moving elements through transfer
        if (currentDetected == pendingDetectedType) {
            if (currentDetected != colorSensor.ElementType.NONE) {
                confirmationCount++;
            }
        } else {
            pendingDetectedType = currentDetected;
            confirmationCount = (currentDetected != colorSensor.ElementType.NONE) ? 1 : 0;
        }

        colorSensor.ElementType confirmedDetected = (confirmationCount >= CONFIRM_FRAMES) ? pendingDetectedType : colorSensor.ElementType.NONE;

        if (confirmedDetected != colorSensor.ElementType.NONE) {
            if (lastDetectedType == colorSensor.ElementType.NONE || confirmedDetected != lastDetectedType) {
                if (confirmedDetected == colorSensor.ElementType.NECTAR) {
                    queue.add('n');
                } else if (confirmedDetected == colorSensor.ElementType.POLLON) {
                    queue.add('p');
                }
                sameColorCounter = 0;
            } else {
                sameColorCounter++;
                if (sameColorCounter >= SAME_COLOR_THRESHOLD) {
                    if (confirmedDetected == colorSensor.ElementType.NECTAR) {
                        queue.add('n');
                    } else if (confirmedDetected == colorSensor.ElementType.POLLON) {
                        queue.add('p');
                    }
                    sameColorCounter = 0;
                }
            }
        } else {
            sameColorCounter = 0;
        }
        lastDetectedType = confirmedDetected;

        telemetry.addData("Shooter Queue", queue.toString());
        telemetry.addData("Queue Size", queue.size());
        telemetry.addData("Sensor Detected", currentDetected.name());
        telemetry.addData("Confirmed Detected", confirmedDetected.name());

        if (transfer.getTransferPower() < 0 || driver2.getButton(GamepadKeys.Button.TRIANGLE) || driver2.getButton(GamepadKeys.Button.CIRCLE)) {
            queue.clear();
        }

        boolean elementdone = driver2.getButton(GamepadKeys.Button.SQUARE);
        if (elementdone && !lastSquareState) {
            popQueue();
        }
        lastSquareState = elementdone;

        boolean rightTriggerActive = driver2.gamepad.right_trigger > 0.5;
        boolean rightBumperActive = driver2.getButton(GamepadKeys.Button.RIGHT_BUMPER);
        boolean leftBumperActive = driver2.getButton(GamepadKeys.Button.LEFT_BUMPER);

        if (leftBumperActive) {
            shooter.setVelocity(controls.getShooterRpmNectar());
        } else if (rightBumperActive) {
            shooter.setVelocity(controls.getShooterRpmPollon());
        } else if (rightTriggerActive) {
            if (queue.isEmpty()) {
                // UNCOMMENT WHEN SHOOTER IS TUNED:
                // gate.close();
                shooter.set(0);
            } else {
                char currentelement = queue.getFirst();
                double targetRpm = (currentelement == 'n') ?
                        controls.getShooterRpmNectar() : controls.getShooterRpmPollon();

                shooter.setVelocity(targetRpm);

                // UNCOMMENT WHEN SHOOTER VELOCITY IS TUNED (AUTOMATIC STABLE SPEED GATE OPENING):
                /*
                boolean stable = shooter.isSpeedStable(targetRpm, 50.0);
                if (stable) {
                    gate.open();
                } else {
                    gate.close();
                }
                */
            }
        } else {
            // UNCOMMENT WHEN SHOOTER IS TUNED:
            // gate.close();
            shooter.set(0);
        }
    }
}
