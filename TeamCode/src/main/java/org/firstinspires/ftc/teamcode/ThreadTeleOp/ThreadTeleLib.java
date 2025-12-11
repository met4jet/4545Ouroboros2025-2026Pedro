package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.robotControl.PIDController;

@Configurable
public abstract class ThreadTeleLib extends OpMode {

    // --- Hardware Devices ---
    protected DcMotor leftFront, leftBack, rightFront, rightBack, intake, outtake;
    protected Limelight3A limelight;
    protected IMU imu;

    // --- Controllers ---
    protected PIDController headingPidController;

    // --- Vision & Drive Constants ---
    public static double STEER_KP = 0.03;
    public static double STEER_KI = 0.0;
    public static double STEER_KD = 0.003;
    public static double MAX_AUTO_STEER = 0.5;
    public static double CAMERA_PITCH_DEGREES = 20.0; // Angle of the camera relative to the ground
    public static double LAUNCH_HEIGHT_INCHES = 12.0; // Height of the shooter from the ground
    public static double HOOP_HEIGHT_INCHES = 30.0; // Height of the target hoop

    // --- Shooter Ballistics ---
    public static double LAUNCH_ANGLE_DEGREES = 45.0;
    public static double SHOOTER_WHEEL_DIAMETER_INCHES = 4.0;
    public static double SHOOTER_MOTOR_MAX_RPM = 312;
    public static double SHOOTER_MOTOR_GEAR_RATIO = 1.0;
    public static double DEFAULT_SHOOTER_POWER = -1;
    public static double GRAVITY_INCHES_PER_SEC_SQ = 386.09;

    // --- Control Hub Orientation (Internal IMU) ---
    // Adjust these to match how your Control Hub is mounted on the robot.
    public static RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection USB_DIR = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // --- Hardware Mapping ---
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotor.class, "outtake");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        imu = hardwareMap.get(IMU.class, "imu");


        // --- Limelight Configuration ---
        limelight.setPollRateHz(100); // Poll data 100 times per second
        limelight.start(); // Start the Limelight
        limelight.pipelineSwitch(0); // Switch to pipeline 0 (BluePipeline)

        // --- Motor & Sensor Configuration ---
        // Standard Mecanum configuration
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // --- Internal IMU Configuration ---
        imu.initialize(
                new IMU.Parameters(
                        new RevHubOrientationOnRobot(
                                RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                                RevHubOrientationOnRobot.UsbFacingDirection.UP
                        )
                )
        );

        headingPidController = new PIDController(STEER_KP, STEER_KI, STEER_KD, 100);

        telemetry.addLine("Robot Initialized Successfully");
        telemetry.update();
    }

    protected void runArcadeDrive() {
        telemetry.addData("Drive Mode", "Arcade");
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;
        applyDrivePowers(x, y, rx);
        updateLimelightTelemetry();
    }

    protected void runSearchMode() {
        telemetry.addData("Drive Mode", "Searching");

        if (isTargetVisible()) {
            // Target found, stop moving.
            applyDrivePowers(0, 0, 0);
            telemetry.addData("Search", "Target Acquired - Stopping");
        } else {
            // No target, spin to find it.
            // 0.3 is a safe searching speed. 1.0 is very fast.
            applyDrivePowers(0, 0, 0.5);
            telemetry.addData("Search", "Scanning...");
        }
        updateLimelightTelemetry();
    }

    protected void runFieldCentricHeadingLockDrive() {
        telemetry.addData("Drive Mode", "Field-Centric Heading Lock");
        double turnCorrection = 0.0;

        // Check if we have a valid target for auto-alignment
        LLResult result = limelight.getLatestResult();
        boolean validTarget = (result != null && result.isValid());

        if (validTarget) {
            double targetError = result.getTx(); // Horizontal offset in degrees
            headingPidController.setConstants(STEER_KP, STEER_KI, STEER_KD);
            turnCorrection = headingPidController.update(-targetError);
            turnCorrection = Range.clip(turnCorrection, -MAX_AUTO_STEER, MAX_AUTO_STEER);
            telemetry.addData("Target Error (tx)", "%.2f", targetError);
        }

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        // Field Centric Calculation
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        // Override manual turn if we are auto-aligning and not manually steering
        double finalTurn = (Math.abs(rx) > 0.1) ? rx : turnCorrection;

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(finalTurn), 1);
        leftFront.setPower((rotY + rotX + finalTurn) / denominator);
        leftBack.setPower((rotY - rotX + finalTurn) / denominator);
        rightFront.setPower((rotY - rotX - finalTurn) / denominator);
        rightBack.setPower((rotY + rotX - finalTurn) / denominator);

        telemetry.addData("Target Visible", validTarget);
        telemetry.addData("Turn Correction", "%.2f", turnCorrection);
        updateLimelightTelemetry();
    }

    // Helper to apply powers to motors
    private void applyDrivePowers(double x, double y, double rx) {
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        leftFront.setPower((y + x + rx) / denominator);
        leftBack.setPower((y - x + rx) / denominator);
        rightFront.setPower((y - x - rx) / denominator);
        rightBack.setPower((y + x - rx) / denominator);
    }

    protected void handleMechanisms() {
        // Intake
        if (gamepad2.a) intake.setPower(1.0);
        else if (gamepad2.b) intake.setPower(-1.0);
        else intake.setPower(0);

        // Outtake / Shooter
        if (gamepad2.x) {
            double shooterPower = DEFAULT_SHOOTER_POWER;
            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                double ty = result.getTy();
                double distance = getDistanceToTarget(ty);
                double calculatedPower = calculateShooterPower(distance, HOOP_HEIGHT_INCHES, LAUNCH_HEIGHT_INCHES);

                // Only use calculated power if it's a valid number
                if (!Double.isNaN(calculatedPower) && calculatedPower != 0) {
                    shooterPower = calculatedPower;
                    telemetry.addData("Shooter", "Auto Power");
                }
                telemetry.addData("Distance to Target", "%.2f in", distance);
            } else {
                 telemetry.addData("Shooter", "Default Power");
            }

            telemetry.addData("Shooter Power", "%.2f", shooterPower);
            outtake.setPower(shooterPower);
        } else if (gamepad2.y) {
            outtake.setPower(1.0); // Manual reverse
        } else {
            outtake.setPower(0);
        }
    }

    // --- Limelight & Ballistics Helpers ---

    // Provide detailed telemetry from Limelight
    private void updateLimelightTelemetry() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            telemetry.addData("LL tx", "%.2f", result.getTx());
            telemetry.addData("LL ty", "%.2f", result.getTy());

            // Tell Limelight robot heading for MegaTag2
            double robotYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            limelight.updateRobotOrientation(robotYaw);

            Pose3D botpose = result.getBotpose_MT2();
            if (botpose != null) {
                telemetry.addData("MT2 Pos", "X:%.2f, Y:%.2f", botpose.getPosition().x, botpose.getPosition().y);
            }
        } else {
            telemetry.addData("Limelight", "No Targets");
        }
    }

    private boolean isTargetVisible() {
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid());
    }

    private double getDistanceToTarget(double ty) {
        double totalAngleRad = Math.toRadians(CAMERA_PITCH_DEGREES + ty);
        return (HOOP_HEIGHT_INCHES - LAUNCH_HEIGHT_INCHES) / Math.tan(totalAngleRad);
    }

    // Full Ballistic Calculation
    private double calculateShooterPower(double targetDistance, double targetHeight, double launchHeight) {
        double dy = targetHeight - launchHeight;
        double launchVelocity = calculateLaunchVelocity(targetDistance, dy);
        return convertVelocityToMotorPower(launchVelocity);
    }

    private double calculateLaunchVelocity(double dx, double dy) {
        double launchAngleRad = Math.toRadians(LAUNCH_ANGLE_DEGREES);
        double term1 = GRAVITY_INCHES_PER_SEC_SQ * dx * dx;
        double term2 = 2 * Math.cos(launchAngleRad) * Math.cos(launchAngleRad) * (dx * Math.tan(launchAngleRad) - dy);

        if (term2 <= 0) return 0.0; // Target unreachable with this angle
        return Math.sqrt(term1 / term2);
    }

    private double convertVelocityToMotorPower(double launchVelocityInchesPerSec) {
        double wheelCircumference = SHOOTER_WHEEL_DIAMETER_INCHES * Math.PI;
        double wheelRotationsPerSec = launchVelocityInchesPerSec / wheelCircumference;
        double motorRotationsPerSec = wheelRotationsPerSec * SHOOTER_MOTOR_GEAR_RATIO;
        double motorRpm = motorRotationsPerSec * 60.0;

        if (SHOOTER_MOTOR_MAX_RPM == 0) return 0;
        // Power is usually -1.0 to 1.0. Assuming negative is shooting direction based on default.
        // Note: You might need to flip the sign depending on your specific motor wiring.
        // The logic below returns a positive magnitude ratio (0 to 1).
        double powerMagnitude = Range.clip(motorRpm / SHOOTER_MOTOR_MAX_RPM, 0, 1.0);

        // Return negative power since default was negative
        return -powerMagnitude;
    }

    @Override
    public void stop() {
        leftFront.setPower(0); leftBack.setPower(0); rightFront.setPower(0); rightBack.setPower(0);
        intake.setPower(0); outtake.setPower(0);
        limelight.stop();
        telemetry.addLine("Robot Stopped");
        telemetry.update();
    }
}
