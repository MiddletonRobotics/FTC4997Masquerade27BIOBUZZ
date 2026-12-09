package org.firstinspires.ftc.teamcode.Subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.motors.Motor;

public class Transfer extends SubsystemBase {
    private final Motor transfer;
    private double currentTransferPower = 0.0;

    public Transfer(final HardwareMap hardwareMap, final String name) {
        transfer = new Motor(hardwareMap, "transfer", Motor.GoBILDA.RPM_312);
        transfer.setRunMode(Motor.RunMode.RawPower);
    }

    public void setTransfer(double power) {
        currentTransferPower = power;
        transfer.set(power);
    }

    public double getTransferPower() {
        return currentTransferPower;
    }
}
