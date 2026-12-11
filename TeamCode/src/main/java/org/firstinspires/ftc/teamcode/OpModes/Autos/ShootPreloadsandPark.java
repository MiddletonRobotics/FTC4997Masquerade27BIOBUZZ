package org.firstinspires.ftc.teamcode.OpModes.Autos;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.Subsystems.Masq;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "ParkFromShoot")
public class ShootPreloadsandPark extends CommandOpMode {

    private Follower follower;
    private Masq robot;
    private Pose parkPose = new Pose(-87, -45, 0);

    private Path parkPath = Paths.through(
            Pose.zero(),
            new Pose(-32, -32, 0),
            parkPose
    ).linear(0, 0);

    private boolean scheduled = false;


    @Override
    public void initialize() {
        follower = Constants.create(hardwareMap);
        robot = new Masq(hardwareMap, telemetry, false);
        telemetry = robot.telemetry;

        follower.setPose(Pose.zero());
    }

    @Override
    public void initialize_loop() {
        follower.update();
        telemetry.addData("X (in)", "%.2f", follower.pose().x());
        telemetry.addData("Y (in)", "%.2f", follower.pose().y());
        telemetry.addData("Heading (°)", "%.2f°", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    @Override
    public void run() {
        if (!scheduled) {
            schedule(new SequentialCommandGroup(

                    new InstantCommand(() -> robot.shooter.setVelocity(1250)),
                    new WaitCommand(2000),

                    new InstantCommand(() -> robot.gate.open()),
                    new InstantCommand(() -> robot.intake.setIntake(1.0)),
                    new InstantCommand(() -> robot.transfer.setTransfer(1.0)),
                    new WaitCommand(3500),
                    new InstantCommand(() -> robot.gate.close()),
                    new InstantCommand(() -> robot.shooter.stop()),
                    new InstantCommand(() -> robot.intake.setIntake(0)),
                    new InstantCommand(() -> robot.transfer.setTransfer(0)),


                    new FollowPathCommand(follower, parkPath),
                    new InstantCommand(() -> follower.hold(parkPose))
            ));
            scheduled = true;
        }
        super.run();
        follower.update();

        telemetry.addData("X (in)", "%.2f", follower.pose().x());
        telemetry.addData("Y (in)", "%.2f", follower.pose().y());
        telemetry.addData("Heading (°)", "%.2f°", Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }
}
