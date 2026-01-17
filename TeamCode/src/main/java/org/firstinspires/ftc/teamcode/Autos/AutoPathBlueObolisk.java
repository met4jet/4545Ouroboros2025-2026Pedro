package org.firstinspires.ftc.teamcode.Autos;
import com.pedropathing.paths.Path;
import com.pedropathing.util.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.TelemetryManager;
import com.bylazar.telemetry.PanelsTelemetry;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.robotControl.ShooterPIDFController;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.follower.Follower;
import com.pedropathing.paths.PathChain;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.nio.file.Paths;

@Autonomous(name = "AutoPathBlueObolisk", group = "Autonomous")
@Configurable // Panels
public class AutoPathBlueObolisk extends OpMode {
    private ShooterPIDFController shooterPIDF;
    public static double SHOOTER_KP = 0.0025;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.00015;
    public static double SHOOTER_KF = 0.0005;
    public Timer pathTimer;
    public Timer opmodeTimer;
    public boolean timerhasran = false;
    private TelemetryManager panelsTelemetry; // Panels Telemetry instance
    private DcMotor intake;
    private DcMotorEx outtakeLeft;
    private DcMotorEx outtakeRight;
    public Follower follower; // Pedro Pathing follower instance
    private int pathState; // Current autonomous path state (state machine)
    //private Paths paths; // Paths defined in the Paths class
    private final Pose startPose = new Pose(20.188, 122.682, Math.toRadians(-37)); // Start Pose of our robot.
    private final Pose scorePose = new Pose(56.4235, 87.24705, Math.toRadians(-45)); // Scoring Pose of our robot. It is facing the goal at a -45 degree angle.
    private final Pose pickup1Pose = new Pose(21.9647, 84.28235, Math.toRadians(180)); // Highest (First Set) of Artifacts from the Spike Mark.
    private final Pose pickup1ControlPoint = new Pose(41.9235, 84.24705);
    private final Pose pickup2Pose = new Pose(24.141, 59.141, Math.toRadians(180)); // Middle (Second Set) of Artifacts from the Spike Mark.
    //private final Pose pickup3Pose = new Pose(49, 135, Math.toRadians(0));
    private Path scorePreload;
    private PathChain grabPickup1, scorePickup1, grabPickup2, scorePickup2, grabPickup3, scorePickup3;

    public void buildPaths() {
        /* This is our scorePreload path. We are using a BezierLine, which is a straight line. */
        scorePreload = new Path(new BezierLine(startPose, scorePose));
        scorePreload.setLinearHeadingInterpolation(startPose.getHeading(), scorePose.getHeading());
    /* Here is an example for Constant Interpolation
    scorePreload.setConstantInterpolation(startPose.getHeading()); */
        /* This is our grabPickup1 PathChain. We are using a single path with a BezierCurve, which is a curved line. */
        grabPickup1 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(56.424, 87.247), new Pose(41.924, 84.247), new Pose(21.965, 84.282)))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickup1Pose.getHeading())
                .build();
        /* This is our scorePickup1 PathChain. We are using a single path with a BezierLine, which is a straight line. */
        scorePickup1 = follower.pathBuilder()
                .addPath(new BezierLine(pickup1Pose, scorePose))
                .setLinearHeadingInterpolation(pickup1Pose.getHeading(), scorePose.getHeading())
                .build();
        /* This is our grabPickup2 PathChain. We are using a single path with a BezierCurve, which is a curved line. */
        grabPickup2 = follower.pathBuilder()
                .addPath(new BezierCurve(new Pose(56.424, 87.247), new Pose(53.318, 58.347), new Pose(24.141, 59.141)))
                .setLinearHeadingInterpolation(scorePose.getHeading(), pickup2Pose.getHeading())
                .build();
        /* This is our scorePickup2 PathChain. We are using a single path with a BezierLine, which is a straight line. */
        scorePickup2 = follower.pathBuilder()
                .addPath(new BezierLine(pickup2Pose, scorePose))
                .setLinearHeadingInterpolation(pickup2Pose.getHeading(), scorePose.getHeading())
                .build();
        /* This is our grabPickup3 PathChain. We are using a single path with a BezierLine, which is a straight line. */
        //grabPickup3 = follower.pathBuilder()
        //.addPath(new BezierLine(scorePose, pickup3Pose))
        //.setLinearHeadingInterpolation(scorePose.getHeading(), pickup3Pose.getHeading())
        // .build();
        /* This is our scorePickup3 PathChain. We are using a single path with a BezierLine, which is a straight line. */
        // scorePickup3 = follower.pathBuilder()
        //.addPath(new BezierLine(pickup3Pose, scorePose))
        //.setLinearHeadingInterpolation(pickup3Pose.getHeading(), scorePose.getHeading())
        //.build();
    }

    /**
     * This is the main loop of the OpMode, it will run repeatedly after clicking "Play".
     **/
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
        telemetry.addData("State", pathState);
        telemetry.addData("Busy", follower.isBusy());
        telemetry.addData("Timer", pathTimer.getElapsedTimeSeconds());
        telemetry.update();
    }

    /**
     * This method is called once at the init of the OpMode.
     **/
    @Override
    public void init() {
        pathTimer = new Timer();
        opmodeTimer = new Timer();
        opmodeTimer.resetTimer();
        follower = Constants.createFollower(hardwareMap);
        buildPaths();
        follower.setStartingPose(startPose);
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtakeLeft = hardwareMap.get(DcMotorEx.class, "outtakeLeft");
        outtakeRight = hardwareMap.get(DcMotorEx.class, "outtakeRight");

        shooterPIDF = new ShooterPIDFController(
                SHOOTER_KP,
                SHOOTER_KI,
                SHOOTER_KD,
                SHOOTER_KF
        );
    }

//    protected void setShooterVelocity(double targetVelocity) {
//
//        double currentVelocityLeft = outtakeLeft.getVelocity();
//        double currentVelocityRight = outtakeRight.getVelocity();
//
//        double avgVelocity = (currentVelocityLeft + currentVelocityRight) / 2.0;
//
//        double output = shooterPIDF.calculate(targetVelocity, avgVelocity);
//
//        // Convert PID output to motor power
//        output = Math.max(0, Math.min(output, 1.0));
//
//        outtakeLeft.setPower(output);
//        outtakeRight.setPower(output);
//    }

    /**
     * This method is called continuously after Init while waiting for "play".
     **/
    @Override
    public void init_loop() {}

    /**
     * This method is called once at the start of the OpMode.
     * It runs all the setup actions, including building paths and starting the path system
     **/
    @Override
    public void start() {
        opmodeTimer.resetTimer();
        setPathState(0);
    }

    /**
     * We do not use this because everything should automatically disable
     **/
    @Override
    public void stop() {}

    public void autonomousPathUpdate() {
        // Add your state machine Here
        // Access paths with paths.pathName
        // Refer to the Pedro Pathing Docs (Auto Example) for an example state machine
        /* You could check for
            - Follower State: "if(!follower.isBusy()) {}"
            - Time: "if(pathTimer.getElapsedTimeSeconds() > 1) {}"
            - Robot Position: "if(follower.getPose().getX() > 36) {}"
            - Use these in the code to utilize the main aspects of the timer and distance
            */
        switch (pathState) {
            case 0:

                follower.followPath(scorePreload);
                setPathState(1);
                break;

            case 1:

                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the scorePose's position */
                if (!follower.isBusy()) {
                    /* Score Preload */
                    /* Since this is a pathChain, we can have Pedro hold the end point while we are grabbing the sample */
                    if (!timerhasran) {
                        timerhasran = true;
                        pathTimer.resetTimer();
                    }

                    outtakeLeft.setPower(0.8);
                    outtakeRight.setPower(0.8);

                    if (pathTimer.getElapsedTimeSeconds() >= 8.6) {
                        outtakeLeft.setPower(0);
                        outtakeRight.setPower(0);
                        timerhasran = false;
                        follower.followPath(grabPickup1, true);
                        setPathState(2);
                    }
                }
                break;

            case 2:

                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the pickup1Pose's position */
                if (!follower.isBusy()) {
                    /* Grab Sample */
                    /* Since this is a pathChain, we can have Pedro hold the end point while we are scoring the sample */
                    if (!timerhasran) {
                        timerhasran = true;
                        pathTimer.resetTimer();
                    }

                    intake.setPower(1);

                    if (pathTimer.getElapsedTimeSeconds() >= 2.7){
                        intake.setPower(0);
                        timerhasran = false;
                        follower.followPath(scorePickup1, true);
                        setPathState(3);
                    }
                }
                break;

            case 3:

                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the scorePose's position */
                if (!follower.isBusy()) {
                    /* Score Sample */
                    /* Since this is a pathChain, we can have Pedro hold the end point while we are grabbing the sample */
                    if (!timerhasran) {
                        timerhasran = true;
                        pathTimer.resetTimer();
                    }

                    outtakeLeft.setPower(0.8);
                    outtakeRight.setPower(0.8);

                    if (pathTimer.getElapsedTimeSeconds() >= 8.2){
                        outtakeLeft.setPower(0);
                        outtakeRight.setPower(0);
                        timerhasran = false;
                        follower.followPath(grabPickup2, true);
                        setPathState(4);
                    }
                }
                break;

            case 4:

                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the pickup2Pose's position */
                if (!follower.isBusy()) {
                    /* Grab Sample */
                    /* Since this is a pathChain, we can have Pedro hold the end point while we are scoring the sample */
                    if (!timerhasran) {
                        timerhasran = true;
                        pathTimer.resetTimer();
                    }

                    intake.setPower(1);

                    if (pathTimer.getElapsedTimeSeconds() >= 3)
                    {
                        intake.setPower(0);
                        timerhasran = false;
                        follower.followPath(scorePickup2, true);
                        setPathState(5);
                    }
                }
                break;
            case 5:
                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the scorePose's position */
                if (!follower.isBusy()) {
                    /* Score Sample */
                    /* Since this is a pathChain, we can have Pedro hold the end point while we are grabbing the sample */
                    if (!timerhasran) {
                        timerhasran = true;
                        pathTimer.resetTimer();
                    }

                    outtakeLeft.setPower(0.8);
                    outtakeRight.setPower(0.8);

                    if (pathTimer.getElapsedTimeSeconds() >= 6) {
                        follower.followPath(grabPickup3, true);
                        setPathState(6);
                    }
                }
                break;
//            case 6:
//                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the pickup3Pose's position */
//                if (!follower.isBusy()) {
//                    /* Grab Sample */
//                    /* Since this is a pathChain, we can have Pedro hold the end point while we are scoring the sample */
//                    follower.followPath(scorePickup3, true);
//                    setPathState(7);
//                }
//                break;
            case 6:
                /* This case checks the robot's position and will wait until the robot position is close (1 inch away) from the scorePose's position */
                if (!follower.isBusy()) {
                    /* Set the state to a Case we won't use or define, so it just stops running an new paths */
                    setPathState(-1);
                }
                break;
        }
    }

    /**
     * These change the states of the paths and actions. It will also reset the timers of the individual switches
     **/
    public void setPathState(int pState) {
        pathState = pState;
        pathTimer.resetTimer();
    }
}

//    public static class Paths {
//        public PathChain Path1;
//        public PathChain Path2;
//        public PathChain Path3;
//        public PathChain Path4;
//        public PathChain Path5;
//
//        public Paths(Follower follower) {
//            Path1 = follower.pathBuilder().addPath(
//                            new BezierLine(
//                                    new Pose(20.188, 122.682),
//                                    new Pose(56.424, 87.247)
//                            )
//                    ).setLinearHeadingInterpolation(Math.toRadians(-37), Math.toRadians(-45))
//
//                    .build();
//
//            Path2 = follower.pathBuilder().addPath(
//                            new BezierCurve(
//                                    new Pose(56.424, 87.247),
//                                    new Pose(41.924, 84.247),
//                                    new Pose(21.965, 84.282)
//                            )
//                    ).setTangentHeadingInterpolation()
//
//                    .build();
//
//            Path3 = follower.pathBuilder().addPath(
//                            new BezierLine(
//                                    new Pose(21.965, 84.282),
//
//                                    new Pose(56.424, 87.247)
//                            )
//                    ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(-45))
//
//                    .build();
//
//            Path4 = follower.pathBuilder().addPath(
//                            new BezierCurve(
//                                    new Pose(56.424, 87.247),
//                                    new Pose(53.318, 58.347),
//                                    new Pose(24.141, 59.141)
//                            )
//                    ).setTangentHeadingInterpolation()
//
//                    .build();
//
//            Path5 = follower.pathBuilder().addPath(
//                            new BezierLine(
//                                    new Pose(24.141, 59.141),
//
//                                    new Pose(56.424, 87.247)
//                            )
//                    ).setLinearHeadingInterpolation(Math.toRadians(180), Math.toRadians(-45))
//
//                    .build();
//        }
//    }