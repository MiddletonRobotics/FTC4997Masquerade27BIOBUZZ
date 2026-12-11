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
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "TwoTipPaths", group = "Autonomous")
public class TwoTipPaths extends CommandOpMode {

    private Follower follower;

    // Poses
    private final Pose start = new Pose(56, 8, Math.toRadians(270));
    private final Pose flower1Pose = new Pose(11, 47, Math.toRadians(180));
    private final Pose awayFromFlower1Pose = new Pose(19, 46, Math.toRadians(180));
    private final Pose toshootcontrol = new Pose(18, 71, 0);
    private final Pose shoot1Pose = new Pose(34, 89, Math.toRadians(180));
    
    private final Pose flower2StartPose = new Pose(34, 89, Math.toRadians(180));
    private final Pose flower2Pose = new Pose(58, 132, Math.toRadians(90));
    private final Pose flower2Through1Pose = new Pose(48, 110, 0);
    
    private final Pose depoll1StartPose = new Pose(58, 132, Math.toRadians(90));
    private final Pose depoll1Pose = new Pose(47, 117, Math.toRadians(90));
    private final Pose depoll2StartPose = new Pose(47, 117, Math.toRadians(90));
    private final Pose depoll2Pose = new Pose(48, 129, Math.toRadians(90));
    private final Pose depoll3StartPose = new Pose(48, 129, Math.toRadians(90));
    private final Pose depoll3Pose = new Pose(57, 132, Math.toRadians(90));
    private final Pose depollControlPose = new Pose(58.3, 119, 0);

    // Paths matching user's diagram/specification
    Path toflower1 = Paths.line(start, flower1Pose).linear(Math.toRadians(270), Math.toRadians(180));
    Path awayFromFlower1 = Paths.line(flower1Pose, awayFromFlower1Pose).linear(Math.toRadians(180), Math.toRadians(173));
    Path toshoot1 = Paths.curve(awayFromFlower1Pose, toshootcontrol, shoot1Pose).linear(Math.toRadians(180), Math.toRadians(180));
    Path toflower2 = Paths.through(flower2StartPose, flower2Through1Pose, flower2Pose).linear(Math.toRadians(180), Math.toRadians(90));
    Path depollonflower2_1 = Paths.line(depoll1StartPose, depoll1Pose).constant(Math.toRadians(90));
    Path depollonflower2_2 = Paths.line(depoll2StartPose, depoll2Pose).constant(Math.toRadians(90));
    Path toshootagain = Paths.curve(depoll3StartPose, depollControlPose, depoll3Pose).constant(Math.toRadians(90));

    private boolean scheduled = false;

    @Override
    public void initialize() {
        follower = Constants.create(hardwareMap);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry(), PanelsTelemetry.INSTANCE.getFtcTelemetry());
        follower.setPose(start);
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

                    new FollowPathCommand(follower, toflower1),
                    new FollowPathCommand(follower, awayFromFlower1),
                    new FollowPathCommand(follower, toshoot1),
                    new FollowPathCommand(follower, toflower2),
                    new FollowPathCommand(follower, depollonflower2_1),
                    new FollowPathCommand(follower, depollonflower2_2),
                    new FollowPathCommand(follower, toshootagain),
                    new InstantCommand(() -> follower.hold(depoll3Pose))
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
