package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class Depollonator {
    private final ServoEx depollonator;
    private final ServoEx depollonatorServo;

    private static final double up = 0.8;
    private static final double depollonate = 0.2;

    private boolean isDown = true;

    public Depollonator(final HardwareMap hardwareMap, final String name) {
        depollonator = new ServoEx(hardwareMap, "depollonator");
        depollonatorServo = new ServoEx(hardwareMap, "depollonatorServo");
        depollonator.set(up);
        depollonatorServo.set(0.0);
    }

    public void toggle() {
        boolean goingDown = isDown;
        depollonator.set(goingDown ? depollonate : up);
        depollonatorServo.set(goingDown ? 0 : 0.5);
        isDown = !isDown;
    }

    public boolean isDown() {
        return isDown;
    }
}
