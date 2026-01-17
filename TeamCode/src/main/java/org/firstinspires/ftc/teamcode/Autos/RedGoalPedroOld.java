package org.firstinspires.ftc.teamcode.Autos; // make sure this aligns with class location

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;


@Autonomous(name = "RedGoalPedroOld")
public class RedGoalPedroOld extends OpMode {

    private Follower follower;
    private Timer pathTimer, actionTimer, opmodeTimer;
    private int pathState;

    private static ElapsedTime timer = new ElapsedTime();
    boolean timerhasran;

    private final Pose startPose = new Pose(144-20, 122, Math.toRadians(225));
    private final Pose score = new Pose(144-42, 96, Math.toRadians(225)); //Score the preloaded balls

    //First row of balls
    private final Pose aboutToIntake = new Pose(144-54, 78, Math.toRadians(0)); //Goes to the first row
    private final Pose intaking = new Pose(144-20, 78, Math.toRadians(0)); //Goes forward to intake
    private final Pose score2 = new Pose(144-42, 96, Math.toRadians(225)); //Score the balls from the first row

    //Second row of balls
    private final Pose aboutToIntake2 = new Pose(144-54, 58, Math.toRadians(0)); //Goes to the second row
    private final Pose intaking2 = new Pose(144-20, 59, Math.toRadians(0)); //Goes forward to intake
    private final Pose score3 = new Pose(144-42, 96, Math.toRadians(225)); //Score the balls from the second row

    private final Pose parking = new Pose(144-20, 54, Math.toRadians(225)); //Score the balls from the first row

//




    private Path autoTest;
    private PathChain toIntake, intakingBalls, scoreTwo, toIntake2, intakingBalls2, scoreThree, goParking;

    public void buildPaths() {
        autoTest = new Path(new BezierLine(startPose, score));
        autoTest.setLinearHeadingInterpolation(startPose.getHeading(), score.getHeading());

        toIntake = follower.pathBuilder()
                .addPath(new BezierLine(score, aboutToIntake))
                .setLinearHeadingInterpolation(score.getHeading(), aboutToIntake.getHeading())
                .build();
        intakingBalls = follower.pathBuilder()
                .addPath(new BezierLine(aboutToIntake, intaking))
                .setLinearHeadingInterpolation(aboutToIntake.getHeading(), intaking.getHeading())
                .build();
        scoreTwo = follower.pathBuilder()
                .addPath(new BezierLine(intaking, score2))
                .setLinearHeadingInterpolation(intaking.getHeading(), score2.getHeading())
                .build();
        toIntake2 = follower.pathBuilder()
                .addPath(new BezierLine(score2, aboutToIntake2))
                .setLinearHeadingInterpolation(score2.getHeading(), aboutToIntake2.getHeading())
                .build();
        intakingBalls2 = follower.pathBuilder()
                .addPath(new BezierLine(aboutToIntake2, intaking2))
                .setLinearHeadingInterpolation(aboutToIntake2.getHeading(), intaking2.getHeading())
                .build();
        scoreThree = follower.pathBuilder()
                .addPath(new BezierLine(intaking2, score3))
                .setLinearHeadingInterpolation(intaking2.getHeading(), score3.getHeading())
                .build();
        goParking = follower.pathBuilder()
                .addPath(new BezierLine(score2, intaking2))
                .setLinearHeadingInterpolation(score3.getHeading(), intaking2.getHeading())
                .build();


    }

    public void autonomousPathUpdate() {
        switch (pathState) {

            //This case goes to the position where we will be shooting
            case 0:
                follower.followPath(autoTest);
                setPathState(1);
                break;


            //This case goes to the first row
            case 1:
                if (!follower.isBusy()) {
                    if (!timerhasran) {
                        timer.reset();
                        timerhasran = true;
                    }
//                    shooter.setVelo(6000);
//                    if(timer.time() > .75){
//                        intake.run();
//                    }
//                    //After 2 seconds of shooting, it goes to intake the balls
//                    if(timer.time() > 1) {
//                        intake.stop();
//                    }
//                    if(timer.time() > 2){
//                        intake.run();
//                    }
                    if (timer.time() > 4.25) {
//                        shooter.setVelo(0);
                        timerhasran = false;
                        follower.followPath(toIntake);
                        setPathState(2);
                    }
                }
                break;


            //This case goes forward to the balls
            case 2:
                //shooterTimer.reset();
                if(follower.isBusy()){
//                    intake.stop();
//                    shooter.stop();
                }
                if (!follower.isBusy()) {
                    if (!timerhasran) {
                        timer.reset();
                        timerhasran = true;
                    }
//                    intake.run();
                    //After 1 second of intaking, it goes forward to ensure
                    if (timer.time() > 1) {
                        follower.followPath(intakingBalls);
                        timerhasran = false;
                        setPathState(3);
                    }
                }
                break;


            //This case score the balls intaked
            case 3:
                if (!follower.isBusy()) {
//                    shooter.run();
                    if (!timerhasran) {
                        timer.reset();
                        timerhasran = true;
                    }
                    if(timer.time() > .35){
//                        intake.stop();
                    }
                    //After 2 seconds of intaking, it goes to shoot
                    if (timer.time() > 1) {
//                        shooter.setVelo(6000);
                        timerhasran = false;
                        follower.followPath(scoreTwo);
                        setPathState(4);
                        timer.reset();
                    }
                }
                break;
            case 4:
                if(follower.isBusy()){
                    if (!timerhasran) {
                        timer.reset();
                        timerhasran = true;
                    }
                    if(timer.time() > .5) {
//                        intake.stop();
                        timerhasran = false;
                    }
                }
                if(!follower.isBusy()){
                    if (!timerhasran) {
                        timer.reset();
                        timerhasran = true;
                    }

//                    if(timer.time() > .75){
//                        intake.run();
//                    }
//                    //After 2 seconds of shooting, it goes to intake the balls
//                    if(timer.time() > 1.5) {
//                        intake.stop();
//                    }
//                    if(timer.time() > 2.5){
//                        intake.run();
//                    }
                    if(timer.time() > 10){
//                        intake.reverse();
                        setPathState(5);
                        follower.followPath(toIntake2);
                    }
                }
        }
    }

    public void setPathState(int pState)
    {
        pathState = pState;
        pathTimer.resetTimer();
    }

    /** This is the main loop of the OpMode, it will run repeatedly after clicking "Play". **/
    @Override
    public void loop() {

        // These loop the movements of the robot, these must be called continuously in order to work
        follower.update();

        autonomousPathUpdate();

        // Feedback to Driver Hub for debugging
        telemetry.addData("path state", pathState);
        telemetry.addData("x", follower.getPose().getX());
        telemetry.addData("y", follower.getPose().getY());
        telemetry.addData("heading", follower.getPose().getHeading());
        telemetry.addData("timeElapsed", timer.time());
        telemetry.update();
    }

    /** This method is called once at the init of the OpMode. **/
    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();

        timerhasran = false;

        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);
        timer.reset();

    }

    /** This method is called continuously after Init while waiting for "play". **/
    @Override
    public void init_loop() {}

    /** This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system **/
    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    /** We do not use this because everything should automatically disable **/
    @Override
    public void stop() {}

}