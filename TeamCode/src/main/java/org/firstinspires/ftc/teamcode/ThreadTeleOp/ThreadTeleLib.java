package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import android.os.Build;
import androidx.annotation.RequiresApi;

import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.stream.CameraStreamSource;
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
    public Servo clawRight;
    public Servo clawLeft;

    private DcMotor leftFront;
    private DcMotor leftBack;
    private DcMotor rightFront;
    private DcMotor rightBack;

    public ThreadHandler th_Claw;
    public ThreadHandler th_Launcher;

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
        // Init everything but April Tag
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.FORWARD);
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        th_Claw = new ThreadHandler();
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);
        imu.resetYaw();
        initAprilTag();
        headingPidController = new PIDController(HEADING_KP, HEADING_KI, HEADING_KD, 10);
        headingPidController.setMaxIntSum(MAX_INTEGRAL_SUM_HEADING);

        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());    }

    private void initAprilTag() {
        // Init April Tag
        aprilTag = new AprilTagProcessor.Builder()
                .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                .build();
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .addProcessor(aprilTag)
                .build();
        FtcDashboard.getInstance().startCameraStream((CameraStreamSource) aprilTag, 0);
    }
    // Claw Threads
    Thread clawOpen = new Thread(() -> { ElapsedTime time = new ElapsedTime(); time.reset(); while(time.milliseconds() < 300) { clawRight.setPosition(1); clawLeft.setPosition(1); } });
    Thread clawClose = new Thread(() -> { ElapsedTime time = new ElapsedTime(); time.reset(); while(time.milliseconds() < 300) { clawRight.setPosition(0); clawLeft.setPosition(0); } });


    // Arcade Drive
    public void ArcadeDrive()
    {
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

    // ... (FieldCentricHeadingLockDrive is unchanged) ...
    @RequiresApi(api = Build.VERSION_CODES.N)
    public void FieldCentricHeadingLockDrive() {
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
        telemetry.addData("Mode", "Field Centric Heading Lock");
        telemetry.addData("Target ID", TARGET_TAG_ID == NO_TAG_SELECTED ? "None" : TARGET_TAG_ID);
        telemetry.addData("Target Visible", targetVisible);
        telemetry.addData("Turn Correction", "%.2f", turnCorrection);
    }

    /**
     * NEW METHOD: Rotates the robot at a fixed speed until a tag is found.
     */
    public void SearchForTagDrive() {
        // Set motors to rotate the robot
        // Positive power to the left side and negative to the right makes it turn right.
            leftFront.setPower(SEARCH_ROTATE_SPEED);
            leftBack.setPower(SEARCH_ROTATE_SPEED);
            rightFront.setPower(-SEARCH_ROTATE_SPEED);
            rightBack.setPower(-SEARCH_ROTATE_SPEED);
            telemetry.addData("Tag Detected", isTargetVisible());
            telemetry.update();
    }

    /**
     * NEW HELPER METHOD: Publicly accessible check for target visibility.
     * @return true if the currently selected TARGET_TAG_ID is visible.
     */
    public boolean isTargetVisible() {
        if (TARGET_TAG_ID == NO_TAG_SELECTED) {
            return false;
        }
        // Get the fresh list of detections
        List<AprilTagDetection> currentDetections = aprilTag.getDetections();
        for (AprilTagDetection detection : currentDetections) {
            if (detection.metadata != null && detection.id == TARGET_TAG_ID) {
                return true; // Found it
            }
        }
        return false; // Didn't find it
    }


    public void claw()
    {
        // ... (claw() method is unchanged) ...
        if (gamepad1.a) { th_Claw.queue(clawOpen); }
        if (gamepad1.b) { th_Claw.queue(clawClose); }
    }

    private void stopMotors() {
        // ... (stopMotors() is unchanged) ...
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
    }

    @Override
    public void stop()
    {
        // ... (stop() is unchanged) ...
        th_Claw.th_kill();
        stopMotors();
        if (visionPortal != null) {
            visionPortal.close();
        }
    }
}