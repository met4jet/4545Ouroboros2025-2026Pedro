package org.firstinspires.ftc.teamcode.TrollTeleOp;

import android.os.Build;
import android.util.Size;

import androidx.annotation.RequiresApi;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.ThreadHandler;
import org.firstinspires.ftc.teamcode.robotControl.PIDController;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
@Config
public abstract class TrollTeleLib extends OpMode
{
    // hardware + config variables
    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;
    //private DcMotor intake;
    //private DcMotor outtake;

    public ThreadHandler th_Intake;
    public ThreadHandler th_Outtake; // Renamed to match outake motor

    private IMU imu;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private FtcDashboard dashboard;

    private PIDController headingPidController;
    public int TARGET_TAG_ID = 20;
    private final int NO_TAG_SELECTED = -1;
    public static double HEADING_KP = 0.002;
    public static double HEADING_KI = 0.000;
    public static double HEADING_KD = 0.0032;
    private static final double MAX_INTEGRAL_SUM_HEADING = 0.25;
    private static final double MAX_AUTO_TURN_SPEED = 1;
    private static final double X_TARGET_POS = 0.0;
    private double lastKnownTagX = 0.0; // Variable to track the last known X position of the tag

    // New configuration for search mode
    private final double SEARCH_ROTATE_SPEED = 0.1; // Speed at which to rotate when searching


    @Override
    public void init()
    {
        // Initialize Dashboard and Telemetry first
        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        // Init hardware
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        //intake = hardwareMap.get(DcMotor.class, "intake");
        //outtake = hardwareMap.get(DcMotor.class, "outtake");


        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        //intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        //outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        th_Intake = new ThreadHandler();
        th_Outtake = new ThreadHandler(); // Initialize the second thread handler

        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);
        imu.resetYaw();
        initAprilTag();
        headingPidController = new PIDController(HEADING_KP, HEADING_KI, HEADING_KD, 10);
        headingPidController.setMaxIntSum(MAX_INTEGRAL_SUM_HEADING);
    }

    private void initAprilTag() {
        // Init April Tag
        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .setCameraResolution(new Size(640, 480))
                .build();
        // Correct way to start stream, without the unnecessary cast
        FtcDashboard.getInstance().startCameraStream(visionPortal, 40);
    }

    // --- Intake/Outtake Threads ---
    // These threads define timed actions. For continuous control, we'''ll use a direct method.
    Thread runIntakeFor1Sec = new Thread(() -> {
        ElapsedTime time = new ElapsedTime();
        //intake.setPower(1.0);
        time.reset();
        while(time.seconds() < 1.0) {
            // Wait
        }
        //intake.setPower(0);
    });

    Thread runOuttakeFor1Sec = new Thread(() -> {
        ElapsedTime time = new ElapsedTime();
        //outtake.setPower(1.0);
        time.reset();
        while(time.seconds() < 1.0) {
            // Wait
        }
        //outtake.setPower(0);
    });

    // --- Intake/Outtake Direct Control Method ---
    // This method will be called repeatedly from the main loop in ThreadTeleOp
    public void handleIntakeAndOuttake() {
        // Gamepad 2 '''A''' runs intake forward, '''B''' runs it backward
        if (gamepad2.a) {
            //intake.setPower(1.0);
        } else if (gamepad2.b) {
            //intake.setPower(-1.0);
        } else {
            //intake.setPower(0);
        }

        // Gamepad 2 '''X''' runs outtake forward, '''Y''' runs it backward
        if (gamepad2.x) {
            //outtake.setPower(1.0);
        } else if (gamepad2.y) {
            //outtake.setPower(-1.0);
        } else {
            //outtake.setPower(0);
        }
    }


    // Arcade Drive
    public void ArcadeDrive()
    {
        telemetry.addData("Mode", "Arcade Drive");
        double right_stick_x = gamepad1.right_stick_x;
        double left_stick_x = gamepad1.left_stick_x;
        double left_stick_y = -gamepad1.left_stick_y;
        if (Math.abs(left_stick_x) < 0.1 && Math.abs(right_stick_x) < 0.1 && Math.abs(left_stick_y) < 0.1) {
            stopMotors();
            return;
        }
        leftFront.setPower((left_stick_y + left_stick_x) + right_stick_x);
        leftBack.setPower((left_stick_y - left_stick_x) + right_stick_x);
        rightFront.setPower((left_stick_y - left_stick_x) - right_stick_x);
        rightBack.setPower((left_stick_y + left_stick_x) - right_stick_x);
    }

    @RequiresApi(api = Build.VERSION_CODES.N)
    public void FieldCentricHeadingLockDrive() {
        telemetry.addData("Mode", "Field Centric Heading Lock");
        telemetry.addData("X Error", lastKnownTagX);
        double tagError = 0; // Default error
        boolean targetVisible = false;
        if (TARGET_TAG_ID != NO_TAG_SELECTED) {
            List<AprilTagDetection> currentDetections = aprilTag.getDetections();
            for (AprilTagDetection detection : currentDetections) {
                if (detection.metadata != null && detection.id == TARGET_TAG_ID) {
                    targetVisible = true;
                    tagError = detection.ftcPose.x; // Use the X coordinate of the tag pose as the error
                    lastKnownTagX = tagError; // Update the last known X position
                    break;
                }
            }
        }

        double turnCorrection = 0;
        if (targetVisible) {
            headingPidController.setConstants(HEADING_KP, HEADING_KI, HEADING_KD);
            // The error is the X offset of the tag from the camera center.
            // A positive X means the tag is to the right, so we need a positive turn to correct.
            turnCorrection = headingPidController.update(tagError - X_TARGET_POS);
            turnCorrection = Range.clip(turnCorrection, -MAX_AUTO_TURN_SPEED, MAX_AUTO_TURN_SPEED);
        } else {
            // Target is not visible, decide which way to turn based on the last known position.
            headingPidController.resetDerivative();
            headingPidController.setIntegralSum(0);
            if (Math.abs(lastKnownTagX) < 1.0) { // A small deadband around the center (in inches)
                turnCorrection = 0; // Don't turn if we lost it in the center
            } else if (lastKnownTagX > 0) {
                turnCorrection = SEARCH_ROTATE_SPEED; // Last seen on the right, turn right.
            } else {
                turnCorrection = -SEARCH_ROTATE_SPEED; // Last seen on the left, turn left.
            }
        }

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double botHeadingRadians = orientation.getYaw(AngleUnit.RADIANS);
        double rotX = x * Math.cos(-botHeadingRadians) - y * Math.sin(-botHeadingRadians);
        double rotY = x * Math.sin(-botHeadingRadians) + y * Math.cos(-botHeadingRadians);

        double combinedTurn = rx;
        // Apply auto-turn correction if the driver is not manually turning.
        // This now applies even when the tag is not visible.
        if (Math.abs(rx) < 0.1) {
            combinedTurn = turnCorrection;
        }

        if (Math.abs(y) < 0.1 && Math.abs(x) < 0.1 && Math.abs(combinedTurn) < 0.05) {
            stopMotors();
            return;
        }

        double leftFrontPower  = rotY + rotX + combinedTurn;
        double rightFrontPower = rotY - rotX - combinedTurn;
        double leftBackPower   = rotY - rotX + combinedTurn;
        double rightBackPower  = rotY + rotX - combinedTurn;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));
        if (max > 1.0) {
            leftFrontPower  /= max;
            rightFrontPower /= max;
            leftBackPower   /= max;
            rightBackPower  /= max;
        }
        
        leftFront.setPower(leftFrontPower);
        rightFront.setPower(rightFrontPower);
        leftBack.setPower(leftBackPower);
        rightBack.setPower(rightBackPower);
        
        telemetry.addData("Target ID", TARGET_TAG_ID == NO_TAG_SELECTED ? "None" : TARGET_TAG_ID);
        telemetry.addData("Target Visible", targetVisible);
        telemetry.addData("Last Known Tag X", "%.2f", lastKnownTagX);
        telemetry.addData("Tag X Error", "%.2f", tagError);
        telemetry.addData("Turn Correction", "%.2f", turnCorrection);
        if (visionPortal != null) {
             telemetry.addData("Camera FPS", "%.2f", visionPortal.getFps());
        }
    }

    public void SearchForTagDrive() {
        telemetry.addData("Mode", "Searching for Tag");
        leftFront.setPower(SEARCH_ROTATE_SPEED);
        leftBack.setPower(SEARCH_ROTATE_SPEED);
        rightFront.setPower(-SEARCH_ROTATE_SPEED);
        rightBack.setPower(-SEARCH_ROTATE_SPEED);
        telemetry.addData("Tag Detected", isTargetVisible());
        lastKnownTagX=0;
    }

    public boolean isTargetVisible() {
        if (TARGET_TAG_ID == NO_TAG_SELECTED) {
            return false;
        }
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null && detection.id == TARGET_TAG_ID) {
                return true; // Found it
            }
        }
        return false; // Didn'''t find it
    }

    private void stopMotors() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
        //intake.setPower(0);
        //outtake.setPower(0); // Also stop outtake motor
    }

    @Override
    public void stop()
    {
        th_Intake.th_kill();
        if (th_Outtake != null) { // Check for null in case it was named differently before
            th_Outtake.th_kill();
        }
        stopMotors();
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}
