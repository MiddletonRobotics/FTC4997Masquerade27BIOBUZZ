package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class Gate {
    private final ServoEx gate;

    private static final double closed = 0.85;
    private static final double open = 0.4;

    private boolean isClosed = true;

    public Gate(final HardwareMap hardwareMap, final String name) {
        gate = new ServoEx(hardwareMap, "gate");
        gate.set(closed);
    }

    public void toggle() {
        gate.set(isClosed ? open : closed);
        isClosed = !isClosed;
    }
    public void open() {
        isClosed = false;
        gate.set(open);
    }

    public void close() {
        isClosed = true;
        gate.set(closed);
    }

    public boolean isDown() {
        return isClosed;
    }
}
