package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import android.os.Build;
import androidx.annotation.RequiresApi;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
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

import com.acmerobotics.dashboard.FtcDashboard;

public abstract class ThreadTeleLib extends OpMode
{
    // hardware + config variables
    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;
    private DcMotor intake;
    private DcMotor outtake;

    public ThreadHandler th_Intake;
    public ThreadHandler th_Outtake; // Renamed to match outake motor

    private IMU imu;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private FtcDashboard dashboard;

    private PIDController headingPidController;
    public int TARGET_TAG_ID = 20;
    private final int NO_TAG_SELECTED = -1;
    private final double HEADING_KP = 0.03;
    private final double HEADING_KI = 0.001;
    private final double HEADING_KD = 0.005;
    private final double MAX_INTEGRAL_SUM_HEADING = 0.25;
    private final double MAX_AUTO_TURN_SPEED = 0.7;
    private final double HEADING_TARGET_DEGREES = 0.0;

    // New configuration for search mode
    private final double SEARCH_ROTATE_SPEED = 0.2; // Speed at which to rotate when searching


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
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotor.class, "outtake");

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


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
                .build();
        // Correct way to start stream, without the unnecessary cast
        FtcDashboard.getInstance().startCameraStream(visionPortal, 20);
    }

    // --- Intake/Outtake Threads ---
    // These threads define timed actions. For continuous control, we'll use a direct method.
    Thread runIntakeFor1Sec = new Thread(() -> {
        ElapsedTime time = new ElapsedTime();
        intake.setPower(1.0);
        time.reset();
        while(time.seconds() < 1.0) {
            // Wait
        }
        intake.setPower(0);
    });

    Thread runOuttakeFor1Sec = new Thread(() -> {
        ElapsedTime time = new ElapsedTime();
        outtake.setPower(1.0);
        time.reset();
        while(time.seconds() < 1.0) {
            // Wait
        }
        outtake.setPower(0);
    });

    // --- Intake/Outtake Direct Control Method ---
    // This method will be called repeatedly from the main loop in ThreadTeleOp
    public void handleIntakeAndOuttake() {
        // Gamepad 2 'A' runs intake forward, 'B' runs it backward
        if (gamepad2.a) {
            intake.setPower(1.0);
        } else if (gamepad2.b) {
            intake.setPower(-1.0);
        } else {
            intake.setPower(0);
        }

        // Gamepad 2 'X' runs outtake forward, 'Y' runs it backward
        if (gamepad2.x) {
            outtake.setPower(1.0);
        } else if (gamepad2.y) {
            outtake.setPower(-1.0);
        } else {
            outtake.setPower(0);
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
        double tagBearingError = 5;
        boolean targetVisible = false;
        if (TARGET_TAG_ID != NO_TAG_SELECTED) {
            List<AprilTagDetection> currentDetections = aprilTag.getDetections();
            for (AprilTagDetection detection : currentDetections) {
                if (detection.metadata != null && detection.id == TARGET_TAG_ID) {
                    targetVisible = true;
                    tagBearingError = detection.ftcPose.bearing;
                    break;
                }
            }
        }
        double turnCorrection = 0;
        if (targetVisible) {
            turnCorrection = headingPidController.update(tagBearingError - HEADING_TARGET_DEGREES);
            turnCorrection = Range.clip(turnCorrection, -MAX_AUTO_TURN_SPEED, MAX_AUTO_TURN_SPEED);
        } else {
            headingPidController.resetDerivative();
            headingPidController.setIntegralSum(0);
        }
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;
        if (Math.abs(y) < 0.1 && Math.abs(x) < 0.1 && Math.abs(rx) < 0.1 && Math.abs(turnCorrection) < 0.05) {
            stopMotors();
            return;
        }
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double botHeadingRadians = orientation.getYaw(AngleUnit.RADIANS);
        double rotX = x * Math.cos(-botHeadingRadians) - y * Math.sin(-botHeadingRadians);
        double rotY = x * Math.sin(-botHeadingRadians) + y * Math.cos(-botHeadingRadians);
        double combinedTurn = rx;
        if (targetVisible) {
            if (Math.abs(rx) > 0.1) {
                combinedTurn = rx;
            } else {
                combinedTurn = turnCorrection;
            }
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
        telemetry.addData("Turn Correction", "%.2f", turnCorrection);
    }

    public void SearchForTagDrive() {
        telemetry.addData("Mode", "Searching for Tag");
        leftFront.setPower(SEARCH_ROTATE_SPEED);
        leftBack.setPower(SEARCH_ROTATE_SPEED);
        rightFront.setPower(-SEARCH_ROTATE_SPEED);
        rightBack.setPower(-SEARCH_ROTATE_SPEED);
        telemetry.addData("Tag Detected", isTargetVisible());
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
        return false; // Didn't find it
    }

    private void stopMotors() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
        intake.setPower(0);
        outtake.setPower(0); // Also stop outtake motor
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