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
import org.firstinspires.ftc.teamcode.robotControl.PIDController;
import org.firstinspires.ftc.teamcode.robotControl.VelocityPIDFController;

import java.util.HashMap;

@Config
public abstract class ThreadTeleLibRed extends OpMode {

    // ================= HARDWARE =================
    protected DcMotor leftFront, leftBack, rightFront, rightBack;
    protected DcMotor intakeTop, intakeBottom;
    protected DcMotorEx outtakeTop, outtakeBottom;
    protected Servo transferGate;
    protected Limelight3A limelight;
    protected IMU imu;

    // ================= CONTROLLERS (KEPT FOR JUDGES) =================
    protected PIDController headingPidController;
    protected VelocityPIDFController outtakeTopPIDF;
    protected VelocityPIDFController outtakeBottomPIDF;

    // ================= DRIVE CONSTANTS =================
    public static double STEER_KP = 0.015;
    public static double STEER_KI = 0.0;
    public static double STEER_KD = 0.003;
    public static double MAX_AUTO_STEER = 0.75;

    // ================= SHOOTER CONSTANTS =================
    public static double SHOOTER_HOLD_POWER = 0;

    // 👉 NEW: dashboard-editable power when Limelight has NO target
    public static double DEFAULT_SHOOTER_POWER_NO_TARGET = 0.75;

    // ================= TA → POWER TABLE =================
    HashMap<Double, Double> taPowerTable = new HashMap<Double, Double>() {{
        put(0.85, .82); //ta, power  <-far
        put(2.91, 0.725); // <- close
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

        // ================= MOTOR DIRECTIONS =================
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        intakeTop.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeBottom.setDirection(DcMotorSimple.Direction.FORWARD);

        outtakeTop.setDirection(DcMotorSimple.Direction.FORWARD);
        outtakeBottom.setDirection(DcMotorSimple.Direction.FORWARD);

        // ================= ZERO POWER =================
        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intakeTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        outtakeTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // ================= LIMELIGHT =================
        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(1);

        // ================= IMU =================
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        ));

        // ================= CONTROLLERS =================
        headingPidController = new PIDController(STEER_KP, STEER_KI, STEER_KD, 100);
        outtakeTopPIDF = new VelocityPIDFController(0.004, 0, 0.0002, 0.00013);
        outtakeBottomPIDF = new VelocityPIDFController(0.004, 0, 0.0002, 0.00013);

        telemetry.addLine("ThreadTeleLibBlue Initialized");
        telemetry.update();
    }

    // ================= DRIVE =================
    protected void runArcadeDrive() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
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
                    headingPidController.update(-result.getTx()),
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

        // ---------- Intake ----------
        if (gamepad1.right_bumper) {
            intakeTop.setPower(1);
            intakeBottom.setPower(1);
        } else if (gamepad1.right_trigger > 0.1) {
            intakeTop.setPower(-1);
            intakeBottom.setPower(-1);
        } else {
            intakeTop.setPower(0);
            intakeBottom.setPower(0);
        }

        if (gamepad1.right_bumper && !gamepad1.left_bumper) {
            transferGate.setPosition(1);
        } else {
            transferGate.setPosition(0.5);
        }

        // ---------- Shooter ----------
        boolean shooterActive = gamepad1.left_bumper;
        double shooterPower = SHOOTER_HOLD_POWER;

        LLResult result = limelight.getLatestResult();

        if (shooterActive) {
            if (result != null && result.isValid()) {
                shooterPower = getPowerFromTa(result.getTa());
            } else {
                shooterPower = DEFAULT_SHOOTER_POWER_NO_TARGET;
            }
        } else if(gamepad1.right_trigger >0.1) {
            outtakeTop.setPower(-1);
            outtakeBottom.setPower(-1);
        }

        if (gamepad1.a){
            outtakeTop.setPower(.54);
            outtakeBottom.setPower(.54);
        }

        outtakeTop.setPower(shooterActive ? shooterPower+.05 : SHOOTER_HOLD_POWER+.1);
        outtakeBottom.setPower(shooterActive ? shooterPower : SHOOTER_HOLD_POWER);

        telemetry.addData("Shooter Active", shooterActive);
        telemetry.addData("Shooter Power", shooterPower);
    }

    // ================= TA LOOKUP =================
    private double getPowerFromTa(double ta) {
        Double[] keys = taPowerTable.keySet().toArray(new Double[0]);
        java.util.Arrays.sort(keys);

        if (ta <= keys[0]) return taPowerTable.get(keys[0]);
        if (ta >= keys[keys.length - 1]) return taPowerTable.get(keys[keys.length - 1]);

        for (int i = 0; i < keys.length - 1; i++) {
            double low = keys[i];
            double high = keys[i + 1];
            if (ta >= low && ta <= high) {
                double t = (ta - low) / (high - low);
                return taPowerTable.get(low) +
                        t * (taPowerTable.get(high) - taPowerTable.get(low));
            }
        }
        return DEFAULT_SHOOTER_POWER_NO_TARGET;
    }

    // ================= LIMELIGHT =================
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

    // ================= STOP =================
    @Override
    public void stop() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);

        intakeTop.setPower(0);
        intakeBottom.setPower(0);

        outtakeTop.setPower(0);
        outtakeBottom.setPower(0);

        limelight.stop();
    }
}
