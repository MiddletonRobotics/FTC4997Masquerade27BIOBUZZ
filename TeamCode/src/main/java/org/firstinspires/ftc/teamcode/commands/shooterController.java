package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.Controls;
import org.firstinspires.ftc.teamcode.subsystems.Masq;
import org.firstinspires.ftc.teamcode.subsystems.colorSensor;

import java.util.LinkedList;

public class shooterController extends CommandBase {
    private final Masq robot;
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

    public shooterController(Masq robot, GamepadEx driver1, GamepadEx driver2, Controls controls) {
        this.robot = robot;
        this.driver1 = driver1;
        this.driver2 = driver2;
        this.controls = controls;

        // Preload queue with 4 pollon ('p') for start of game / autonomous
        queue.add('p');
        queue.add('p');
        queue.add('p');
        queue.add('p');

        addRequirements(robot.shooter);
    }

    public void popQueue() {
        if (!queue.isEmpty()) {
            char firstelement = queue.getFirst();
            while (!queue.isEmpty() && queue.getFirst() == firstelement) {
                queue.removeFirst();
            }
            // UNCOMMENT WHEN SHOOTER IS TUNED:
            // robot.gate.close();
            if (queue.isEmpty()) {
                robot.shooter.set(0);
            }
        }
    }

    @Override
    public void execute() {
        colorSensor.ElementType currentDetected = robot.colorSensor.getDetectedType();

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

        robot.telemetry.addData("Shooter Queue", queue.toString());
        robot.telemetry.addData("Queue Size", queue.size());
        robot.telemetry.addData("Sensor Detected", currentDetected.name());
        robot.telemetry.addData("Confirmed Detected", confirmedDetected.name());

        if (robot.transfer.getTransferPower() < 0 || driver2.getButton(GamepadKeys.Button.TRIANGLE) || driver2.getButton(GamepadKeys.Button.CIRCLE)) {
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
            robot.shooter.setVelocity(controls.getShooterRpmNectar());
        } else if (rightBumperActive) {
            robot.shooter.setVelocity(controls.getShooterRpmPollon());
        } else if (rightTriggerActive) {
            if (queue.isEmpty()) {
                // UNCOMMENT WHEN SHOOTER IS TUNED:
                // robot.gate.close();
                robot.shooter.set(0);
            } else {
                char currentelement = queue.getFirst();
                double targetRpm = (currentelement == 'n') ?
                        controls.getShooterRpmNectar() : controls.getShooterRpmPollon();

                robot.shooter.setVelocity(targetRpm);

                // UNCOMMENT WHEN SHOOTER VELOCITY IS TUNED (AUTOMATIC STABLE SPEED GATE OPENING):
                /*
                boolean stable = robot.shooter.isSpeedStable(targetRpm, 50.0);
                if (stable) {
                    robot.gate.open();
                } else {
                    robot.gate.close();
                }
                */
            }
        } else {
            // UNCOMMENT WHEN SHOOTER IS TUNED:
            // robot.gate.close();
            robot.shooter.set(0);
        }
    }
}
