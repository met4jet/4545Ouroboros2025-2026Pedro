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
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import com.seattlesolvers.solverslib.controller.PIDFController;

import java.util.HashMap;

@Configurable
@Config
public abstract class ThreadTeleLibBlue extends OpMode {

    // ================= HARDWARE =================
    protected DcMotor leftFront, leftBack, rightFront, rightBack;
    protected DcMotor intakeTop, intakeBottom;
    protected DcMotorEx outtakeTop, outtakeBottom;
    protected Servo transferGate;
    protected Limelight3A limelight;
    protected IMU imu;

    // ================= DRIVE CONSTANTS =================
    public static double STEER_KP = 0.03;
    public static double STEER_KI = 0.0;
    public static double STEER_KD = 0.003;
    public static double MAX_AUTO_STEER = 0.75;

    // ================= PIDF COEFFICIENTS (Dashboard Editable) =================
    // Bottom wheel PIDF
    public static double BOTTOM_kP = 0.028;
    public static double BOTTOM_kI = 0.0;
    public static double BOTTOM_kD = 0.00010;
    public static double BOTTOM_kF = 0.00005;

    // Top wheel PIDF
    public static double TOP_kP = 0.025;
    public static double TOP_kI = 0.0;
    public static double TOP_kD = 0.00010;
    public static double TOP_kF = 0.00005;

    private PIDFController topPIDF;
    private PIDFController bottomPIDF;

    // ================= SHOOTER CONSTANTS =================
    public static double DEFAULT_VELOCITY_NO_TARGET = 750;
    public static double HOLD_POWER_EQUIVALENT = 0.1;
    public static double MAX_TICKS_PER_SEC = 6000;

    // ================= TA → VELOCITY TABLE =================
    HashMap<Double, Double> taVelocityTable = new HashMap<Double, Double>() {{
        put(0.278, 1150.0);// far
        put(0.6152373272925615, 770.0);
        put(0.865, 765.0);
        put(0.948,760.0);
        put(1.376128476113081, 745.0);
        put(1.8927112221717834, 730.0);
        put(2.0763, 730.0);   // close
    }};

    // ================= INIT =================
    @Override
    public void init() {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Drive
        leftFront  = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack   = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack  = hardwareMap.get(DcMotor.class, "rightBack");

        // Intake
        intakeTop    = hardwareMap.get(DcMotor.class, "intakeTop");
        intakeBottom = hardwareMap.get(DcMotor.class, "intakeBottom");

        // Outtake
        outtakeTop    = hardwareMap.get(DcMotorEx.class, "outtakeTop");
        outtakeBottom = hardwareMap.get(DcMotorEx.class, "outtakeBottom");

        transferGate = hardwareMap.get(Servo.class, "transferGate");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        imu = hardwareMap.get(IMU.class, "imu");

        // Directions
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeTop.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeBottom.setDirection(DcMotorSimple.Direction.FORWARD);

        outtakeTop.setDirection(DcMotorSimple.Direction.FORWARD);
        outtakeBottom.setDirection(DcMotorSimple.Direction.FORWARD);

        // Zero power
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtakeTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        outtakeTop.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtakeBottom.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // PIDF
        topPIDF = new PIDFController(TOP_kP, TOP_kI, TOP_kD, TOP_kF);
        bottomPIDF = new PIDFController(BOTTOM_kP, BOTTOM_kI, BOTTOM_kD, BOTTOM_kF);

        // Limelight
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(0);

        // IMU
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));
    }

    // ================= DRIVE =================
    protected void runArcadeDrive() {
        double y = gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;
        applyDrive(x, y, rx);
        updateLimelightTelemetry();
    }

    protected void runSearchMode() {
        applyDrive(0, 0, isTargetVisible() ? 0 : 0.5);
        updateLimelightTelemetry();
    }

    protected void runFieldCentricHeadingLockDrive() {

        double turnCorrection = 0;

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            turnCorrection = Range.clip(
                    (-result.getTx()) * STEER_KP,
                    -MAX_AUTO_STEER,
                    MAX_AUTO_STEER
            );
        }

        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = Math.abs(gamepad1.right_stick_x) > 0.1
                ? gamepad1.right_stick_x
                : turnCorrection;

        double heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

        applyDrive(rotX, rotY, rx);
    }

    private void applyDrive(double x, double y, double rx) {
        double denom = Math.max(Math.abs(x) + Math.abs(y) + Math.abs(rx), 1);
        leftFront.setPower((y + x + rx) / denom);
        leftBack.setPower((y - x + rx) / denom);
        rightFront.setPower((y - x - rx) / denom);
        rightBack.setPower((y + x - rx) / denom);
    }

    // ================= MECHANISMS =================
    protected void handleMechanisms() {

        // Intake
        if (gamepad1.right_bumper) {
            intakeTop.setPower(1);
            intakeBottom.setPower(1);
        } else if (gamepad1.right_trigger > 0.1) {
            intakeTop.setPower(-.3);
            intakeBottom.setPower(-.3);
        } else {
            intakeTop.setPower(0);
            intakeBottom.setPower(0);
        }

        // Shooter velocity logic
        boolean shooterActive = gamepad1.left_bumper;
        double targetVelocity;

        LLResult result = limelight.getLatestResult();

        if (shooterActive) {
            transferGate.setPosition(1);

            if (result != null && result.isValid()) {
                targetVelocity = getVelocityFromTa(result.getTa());
            } else {
                targetVelocity = DEFAULT_VELOCITY_NO_TARGET;
            }
        } else {
            transferGate.setPosition(0);
            targetVelocity = HOLD_POWER_EQUIVALENT * MAX_TICKS_PER_SEC;
        }

        topPIDF.setPIDF(TOP_kP, TOP_kI, TOP_kD, TOP_kF);
        bottomPIDF.setPIDF(BOTTOM_kP, BOTTOM_kI, BOTTOM_kD, BOTTOM_kF);

        double currentTopVel = outtakeTop.getVelocity();
        double currentBottomVel = outtakeBottom.getVelocity();

        double topPower = Range.clip(topPIDF.calculate(currentTopVel, targetVelocity), -1, 1);
        double bottomPower = Range.clip(bottomPIDF.calculate(currentBottomVel, targetVelocity), -1, 1);

        outtakeTop.setPower(topPower);
        outtakeBottom.setPower(bottomPower);

        telemetry.addData("Top Velocity", currentTopVel);
        telemetry.addData("Bottom Velocity", currentBottomVel);
        telemetry.addData("Target Velocity", targetVelocity);
        if (result != null && result.isValid())
            telemetry.addData("TA", result.getTa());
    }

    private double getVelocityFromTa(double ta) {

        Double[] keys = taVelocityTable.keySet().toArray(new Double[0]);
        java.util.Arrays.sort(keys);

        if (ta <= keys[0]) return taVelocityTable.get(keys[0]);
        if (ta >= keys[keys.length - 1]) return taVelocityTable.get(keys[keys.length - 1]);

        for (int i = 0; i < keys.length - 1; i++) {
            double low = keys[i];
            double high = keys[i + 1];
            if (ta >= low && ta <= high) {
                double t = (ta - low) / (high - low);
                return taVelocityTable.get(low) +
                        t * (taVelocityTable.get(high) - taVelocityTable.get(low));
            }
        }

        return DEFAULT_VELOCITY_NO_TARGET;
    }

    private void updateLimelightTelemetry() {
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            telemetry.addData("LL ta", result.getTa());
            telemetry.addData("LL tx", result.getTx());
        } else {
            telemetry.addData("LL ta", "NO TARGET");
            telemetry.addData("LL tx", "NO TARGET");
        }
    }

    public boolean isTargetVisible() {
        LLResult result = limelight.getLatestResult();
        return result != null && result.isValid();
    }

    @Override
    public void stop() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
        outtakeTop.setPower(0);
        outtakeBottom.setPower(0);
        limelight.stop();
    }
}