package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class Gate {
    private final ServoEx gate;

    private static final double closed = 0.85;
    private static final double open = 0.5;

    private boolean isClosed = true;
    private final ElapsedTime closeTimer = new ElapsedTime();
    private boolean hasClosedOnce = false;

    public Gate(final HardwareMap hardwareMap, final String name) {
        gate = new ServoEx(hardwareMap, "gate");
    }

    public void toggle() {
        if (isClosed) {
            open();
        } else {
            close();
        }
    }

    public void open() {
        if (isClosed && hasClosedOnce && closeTimer.seconds() < 0.5) {
            return;
        }
        isClosed = false;
        gate.set(open);
    }

    public void close() {
        if (!isClosed) {
            isClosed = true;
            gate.set(closed);
            closeTimer.reset();
            hasClosedOnce = true;
        }
    }

    public boolean isDown() {
        return isClosed;
    }
}
