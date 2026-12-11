package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.motors.CRServo;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class Depollonator {
    private final ServoEx depollonator;
    private final CRServo depollonatorServo;

    private static final double up = 0.95;
    private static final double depollonate = 0.2;

    private boolean isDown = true;

    public Depollonator(final HardwareMap hardwareMap, final String name) {
        depollonator = new ServoEx(hardwareMap, "depollonator");
        depollonatorServo = new CRServo(hardwareMap, "depollonatorServo");
        depollonatorServo.set(0.0);
    }

    public void toggle() {
        boolean goingDown = isDown;
        depollonator.set(goingDown ? depollonate : up);
        depollonatorServo.set(goingDown ? 1.0 : 0.0);
        isDown = !isDown;
    }

    public boolean isDown() {
        return isDown;
    }
}
