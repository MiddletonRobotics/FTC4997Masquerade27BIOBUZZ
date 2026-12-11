package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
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

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "TunedRoutineAuto", group = "Autonomous")
public class TuneTests extends CommandOpMode {

    private Follower follower;
    Path forwardPath = Paths.line(Pose.zero(), new Pose(24, 0, 0)).constant(0);

    Path backPath = Paths.line(new Pose(24, 0, 0), Pose.zero()).constant(0);

    Path leftPath = Paths.line(Pose.zero(), new Pose(0, 24, 0)).constant(0);

    Path rightPath = Paths.line(new Pose(0, 24, 0), Pose.zero()).constant(0);

    Pose circleStart = new Pose(0, 0, 0);
    Pose circleMid = new Pose(48, 0, Math.PI);

    Path circlePart1 = Paths.through(circleStart, new Pose(24, 24, 0), circleMid).linear(0, Math.PI);
    Path circlePart2 = Paths.through(circleMid, new Pose(24, -24, Math.PI), circleStart).linear(Math.PI, 0);

    private boolean scheduled = false;

    @Override
    public void initialize() {
        follower = Constants.create(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry(), PanelsTelemetry.INSTANCE.getFtcTelemetry());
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
                    new FollowPathCommand(follower, forwardPath),
                    new WaitCommand(500),

                    new FollowPathCommand(follower, backPath),
                    new WaitCommand(500),

                    new FollowPathCommand(follower, leftPath),
                    new WaitCommand(500),

                    new FollowPathCommand(follower, rightPath),
                    new WaitCommand(500),

                    new FollowPathCommand(follower, circlePart1),
                    new FollowPathCommand(follower, circlePart2),

                    new InstantCommand(() -> follower.hold(circleStart))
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
