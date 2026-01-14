package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.robotControl.PIDController;
import org.firstinspires.ftc.teamcode.robotControl.ShooterPIDFController;

import java.util.HashMap;

@Configurable
public abstract class ThreadTeleLibBlue extends OpMode {

    // --- Hardware Devices ---
    protected DcMotor leftFront, leftBack, rightFront, rightBack, intake;
    protected DcMotorEx outtakeLeft, outtakeRight;
    protected Limelight3A limelight;
    protected IMU imu;

    // --- Controllers ---
    protected PIDController headingPidController;

    // --- Vision & Drive Constants ---
    public static double STEER_KP = 0.03;
    public static double STEER_KI = 0.0;
    public static double STEER_KD = 0.003;
    public static double MAX_AUTO_STEER = 0.75;

    public static double CAMERA_PITCH_DEGREES = 20.0;
    public static double LAUNCH_HEIGHT_INCHES = 11.0;
    public static double HOOP_HEIGHT_INCHES = 30.0;

    public static double DEFAULT_SHOOTER_POWER = 1;
    public static double LAUNCH_ANGLE_DEGREES = 70;
    public static double SHOOTER_WHEEL_DIAMETER_INCHES = 4.0;
    public static double SHOOTER_MOTOR_MAX_RPM = 6000;
    public static double SHOOTER_MOTOR_GEAR_RATIO = 1.0;
    public static double GRAVITY_INCHES_PER_SEC_SQ = 386.09;

    public static double SHOOTER_KP = 0.0025;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.00015;
    public static double SHOOTER_KF = 0.0005;

    private ShooterPIDFController shooterPIDF;


    public static double TA_MIN = 0.8;      // far target
    public static double TA_MAX = 6.0;      // close target

    public static double VELOCITY_MIN = 1550; // ticks/sec (far)
    public static double VELOCITY_MAX = 2100; // ticks/sec (close)

    public static double VELOCITY_SMOOTHING = 0.15;

    private double currentShooterVelocity = 0;

    // --------------------------
    // Lookup table for power at distances (inches)
    // --------------------------
    HashMap<Integer, Double> powerTable = new HashMap<Integer, Double>() {{
        put(14, 0.86);
        put(35, 0.89);
        put(53, 0.93);
        put(71, 0.95);
        put(89, 0.98);
        put(107, 1.00);
    }};

    public static RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIR =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static RevHubOrientationOnRobot.UsbFacingDirection USB_DIR =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtakeLeft = hardwareMap.get(DcMotorEx.class, "outtakeLeft");
        outtakeRight = hardwareMap.get(DcMotorEx.class, "outtakeRight");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        imu = hardwareMap.get(IMU.class, "imu");

        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(0);

        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        outtakeLeft.setDirection(DcMotorEx.Direction.REVERSE);
        outtakeRight.setDirection(DcMotorEx.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        outtakeLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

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

        shooterPIDF = new ShooterPIDFController(
                SHOOTER_KP,
                SHOOTER_KI,
                SHOOTER_KD,
                SHOOTER_KF
        );
    }

    protected void setShooterVelocity(double targetVelocity) {

        double currentVelocityLeft = outtakeLeft.getVelocity();
        double currentVelocityRight = outtakeRight.getVelocity();

        double avgVelocity = (currentVelocityLeft + currentVelocityRight) / 2.0;

        double output = shooterPIDF.calculate(targetVelocity, avgVelocity);

        // Convert PID output to motor power
        output = Math.max(0, Math.min(output, 1.0));

        outtakeLeft.setPower(output);
        outtakeRight.setPower(output);
    }

    protected void updateShooterUsingLimelightTA() {

        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) {
            setShooterVelocity(0);
            return;
        }

        double ta = result.getTa();

        double targetVelocity = Range.scale(
                ta,
                TA_MIN,
                TA_MAX,
                VELOCITY_MIN,
                VELOCITY_MAX
        );
        targetVelocity = Range.clip(targetVelocity, VELOCITY_MIN, VELOCITY_MAX);

        currentShooterVelocity += (targetVelocity - currentShooterVelocity) * VELOCITY_SMOOTHING;

        setShooterVelocity(currentShooterVelocity);

        telemetry.addData("Shooter TA", ta);
        telemetry.addData("Shooter Velocity (TPS)", currentShooterVelocity);
    }

    // DRIVE MODES ==================================================================

    protected void runArcadeDrive() {
        telemetry.addData("Drive Mode", "Arcade");
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;
        applyDrivePowers(x, y, rx);
        updateLimelightTelemetry();
    }

    protected void runSearchMode() {
        telemetry.addData("Drive Mode", "Searching");

        if (isTargetVisible()) {
            applyDrivePowers(0, 0, 0);
            telemetry.addData("Search", "Target Acquired - Stopping");
        } else {
            applyDrivePowers(0, 0, 0.5);
            telemetry.addData("Search", "Scanning...");
        }
        updateLimelightTelemetry();
    }

    protected void runFieldCentricHeadingLockDrive() {
        telemetry.addData("Drive Mode", "Field-Centric Heading Lock");

        double turnCorrection = 0.0;
        LLResult result = limelight.getLatestResult();
        boolean validTarget = (result != null && result.isValid());

        if (validTarget) {
            double targetError = result.getTx();
            headingPidController.setConstants(STEER_KP, STEER_KI, STEER_KD);
            turnCorrection = headingPidController.update(-targetError);
            turnCorrection = Range.clip(turnCorrection, -MAX_AUTO_STEER, MAX_AUTO_STEER);
            telemetry.addData("Target Error (tx)", "%.2f", targetError);
        }

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        double finalTurn = (Math.abs(rx) > 0.1) ? rx : turnCorrection;

        double denominator =
                Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(finalTurn), 1);

        leftFront.setPower((rotY + rotX + finalTurn) / denominator);
        leftBack.setPower((rotY - rotX + finalTurn) / denominator);
        rightFront.setPower((rotY - rotX - finalTurn) / denominator);
        rightBack.setPower((rotY + rotX - finalTurn) / denominator);

        telemetry.addData("Target Visible", validTarget);
        telemetry.addData("Turn Correction", "%.2f", turnCorrection);

        updateLimelightTelemetry();
    }

    private void applyDrivePowers(double x, double y, double rx) {
        double denominator =
                Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

        leftFront.setPower((y + x + rx) / denominator);
        leftBack.setPower((y - x + rx) / denominator);
        rightFront.setPower((y - x - rx) / denominator);
        rightBack.setPower((y + x - rx) / denominator);
    }

    // SHOOTER / MECHANISMS =========================================================

    protected void handleMechanisms() {
        // Default Outtake
        if (gamepad2.dpad_up){
            outtakeLeft.setPower(1);
            outtakeRight.setPower(1);
        } else {
            outtakeLeft.setPower(0);
            outtakeRight.setPower(0);
        }

        // Intake
        if (gamepad2.a) intake.setPower(1.0);
        else if (gamepad2.b) intake.setPower(-1.0);
        else intake.setPower(0);

        // Outtake / Shooter
        if (gamepad2.x) {
            LLResult result = limelight.getLatestResult();
            double shooterPower = DEFAULT_SHOOTER_POWER;

            if (result != null && result.isValid()) {

                double ty = result.getTy();
                double distance = getDistanceToTarget(ty);

                // ---------------------------
                // NEW LOOKUP-TABLE SHOOTER POWER
                // ---------------------------
                shooterPower = getPowerFromTable(distance);

                telemetry.addData("Shooter Mode", "Lookup Table");
                telemetry.addData("Distance to Target", "%.2f in", distance);
            } else {
                telemetry.addData("Shooter Mode", "Default Power");
            }

            shooterPower = Range.clip(shooterPower, 0.15, 1.0);
            telemetry.addData("Shooter Power", "%.2f", shooterPower +.05);

            outtakeLeft.setVelocity(shooterPower);
            outtakeRight.setVelocity(shooterPower);

        } else if (gamepad2.y) {
            outtakeLeft.setPower(-1.0);
            outtakeRight.setPower(-1.0);
        } else {
            outtakeLeft.setPower(0);
            outtakeRight.setPower(0);
        }
    }

    // LOOKUP TABLE INTERPOLATION ===================================================

    private double getPowerFromTable(double dist) {

        int[] keys = {14, 35, 53, 71, 89, 107};

        if (dist <= 14) return powerTable.get(14);
        if (dist >= 107) return powerTable.get(107);

        for (int i = 0; i < keys.length - 1; i++) {
            int low = keys[i];
            int high = keys[i + 1];

            if (dist >= low && dist <= high) {
                double lowPower = powerTable.get(low);
                double highPower = powerTable.get(high);

                double t = (dist - low) / (high - low);
                return lowPower + t * (highPower - lowPower);
            }
        }

        return 0.9; // fallback
    }

    // LIMELIGHT HELPERS ============================================================

    private void updateLimelightTelemetry() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            telemetry.addData("LL tx", "%.2f", result.getTx());
            telemetry.addData("LL ty", "%.2f", result.getTy());

            double robotYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
            limelight.updateRobotOrientation(robotYaw);

            Pose3D bp = result.getBotpose_MT2();
            if (bp != null) {
                telemetry.addData("MT2 Pos", "X:%.2f, Y:%.2f",
                        bp.getPosition().x, bp.getPosition().y);
            }
        } else {
            telemetry.addData("Limelight", "No Targets");
        }
    }

    public boolean isTargetVisible() {
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid());
    }

    private double getDistanceToTarget(double ty) {
        double totalAngleRad = Math.toRadians(CAMERA_PITCH_DEGREES + ty);
        return (HOOP_HEIGHT_INCHES - LAUNCH_HEIGHT_INCHES) / Math.tan(totalAngleRad);
    }

    // BALLISTICS (kept unchanged but unused now) ====================================

    private double calculateShooterPower(double targetDistance, double targetHeight, double launchHeight) {
        double dy = targetHeight - launchHeight;
        double launchVelocity = calculateLaunchVelocity(targetDistance, dy);
        return convertVelocityToMotorPower(launchVelocity);
    }

    private double calculateLaunchVelocity(double dx, double dy) {
        double launchAngleRad = Math.toRadians(LAUNCH_ANGLE_DEGREES);

        double term1 = GRAVITY_INCHES_PER_SEC_SQ * dx * dx;
        double term2 = 2 * Math.cos(launchAngleRad) * Math.cos(launchAngleRad) *
                (dx * Math.tan(launchAngleRad) - dy);

        if (term2 <= 0) return 0.0;

        return Math.sqrt(term1 / term2);
    }

    private double convertVelocityToMotorPower(double launchVelocityInchesPerSec) {
        double wheelCirc = SHOOTER_WHEEL_DIAMETER_INCHES * Math.PI;
        double wheelRPS = launchVelocityInchesPerSec / wheelCirc;
        double motorRPS = wheelRPS * SHOOTER_MOTOR_GEAR_RATIO;
        double motorRPM = motorRPS * 60.0;

        if (SHOOTER_MOTOR_MAX_RPM == 0) return 0;
        return Range.clip(motorRPM / SHOOTER_MOTOR_MAX_RPM, 0, 1.0);
    }

    @Override
    public void stop() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
        intake.setPower(0);
        outtakeLeft.setPower(0);
        outtakeRight.setPower(0);
        limelight.stop();
        telemetry.addLine("Robot Stopped");
        telemetry.update();
    }
}
