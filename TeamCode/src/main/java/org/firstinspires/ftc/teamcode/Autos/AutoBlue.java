package org.firstinspires.ftc.teamcode.Autos;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import  com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.pedroPathing.*;

@Autonomous(name = "AutoBlue", group = "Autonomous")
public class AutoBlue extends OpMode
{
    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private int pathState;

    private final Pose startPose = new Pose(63, 9, Math.toRadians(90));
    private final Pose scorePose = new Pose(60, 85, Math.toRadians(135));
    private final Pose pickup11Pose = new Pose(60, 35, Math.toRadians(0));
    private final Pose pickup12Pose = new Pose(17, 35, Math.toRadians(0));
    private final Pose endPose = new Pose(105, 33, Math.toRadians(90));

    private Path scorePreload;
    private PathChain grabPickup11, grabPickup12, scorePickup1, endPosition;

    public void buildPaths()
    {
        scorePreload = new Path(new BezierLine(startPose, scorePose));
        scorePreload.setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading());

        grabPickup11 = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, pickup11Pose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickup11Pose.getHeading())
                .build();
        grabPickup12 = follower.pathBuilder()
                .addPath(new BezierLine(pickup11Pose, pickup12Pose))
                .setLinearHeadingInterpolation(pickup11Pose.getHeading(), pickup12Pose.getHeading())
                .build();

        scorePickup1 = follower.pathBuilder()
                .addPath(new BezierLine(pickup12Pose, scorePose))
                .setLinearHeadingInterpolation(pickup12Pose.getHeading(), scorePose.getHeading())
                .build();
        endPosition = follower.pathBuilder()
                .addPath(new BezierLine(scorePose, endPose))
                .setLinearHeadingInterpolation(scorePose.getHeading(), endPose.getHeading())
                .build();
    }

    public void autonomousPathUpdate()
    {
        switch (pathState)
        {
            case 0:
                follower.followPath(scorePreload);
                setPathState(1);
                break;
            case 1:
                if(!follower.isBusy()) {
                    follower.followPath(grabPickup11,true);
                    setPathState(2);
                }
                break;
            case 2:
                if(!follower.isBusy()) {
                    follower.followPath(grabPickup12,true);
                    setPathState(3);
                }
                break;
            case 3:
                if(!follower.isBusy())
                {
                    follower.followPath(scorePickup1,true);
                    setPathState(4);
                }
                break;
            case 4:
                if(!follower.isBusy())
                {
                    setPathState(-1);
                }
                break;
        }
    }

    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }

    @Override
    public void loop()
    {
        follower.update();
        autonomousPathUpdate();

        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.update();
    }

    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);
    }

    @Override
    public void init_loop() {}

    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }
    @Override
    public void stop() {}
}