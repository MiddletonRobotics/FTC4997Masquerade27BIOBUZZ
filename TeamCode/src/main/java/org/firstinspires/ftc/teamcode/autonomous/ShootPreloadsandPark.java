package org.firstinspires.ftc.teamcode.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.subsystems.Masq;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "ParkFromShoot")
public class ShootPreloadsandPark extends CommandOpMode {

    private Follower follower;
    private Masq robot;
    private Pose parkPose = new Pose(-87, -45, 0);


    private final Pose point1 = new Pose(-60, -67, Math.toRadians(60));

    Path path1 = Paths.line(Pose.zero(), point1).linear(0,60);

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

                    // hold 1250 RPM, feed whenever at speed, stop 3.5 s after the first shot
                    new ShootCommand(robot, 1250, 3500).withTimeout(6000),
                    new InstantCommand(() -> robot.intake.setIntake(0)),
                    new InstantCommand(() -> robot.transfer.setTransfer(0)),
                    new FollowPathCommand(follower, path1),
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
