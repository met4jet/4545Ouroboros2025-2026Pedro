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
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robotControl.PIDController;

import java.util.HashMap;

@Configurable
public abstract class ThreadTeleLibBlue extends OpMode {

    // --- Hardware Devices ---
    protected DcMotor leftFront, leftBack, rightFront, rightBack, intakeTop, intakeBottom;
    protected DcMotorEx outtakeTop, outtakeBottom;
    protected Limelight3A limelight;
    protected IMU imu;

    // --- Controllers ---
    protected PIDController headingPidController;

    // --- Drive / Vision Constants ---
    public static double STEER_KP = 0.3;
    public static double STEER_KI = 0.0;
    public static double STEER_KD = 0.03;
    public static double MAX_AUTO_STEER = 1;

    // --- Shooter Constants ---
    public static double DEFAULT_SHOOTER_POWER = 0.85;

    // --------------------------
    // TA → POWER LOOKUP TABLE
    // (Tune these values on-field)
    // --------------------------
    HashMap<Double, Double> taPowerTable = new HashMap<Double, Double>() {{
        put(0.26, 1.00);   // far
        put(.70, 0.935);
        put(1.3, 0.85);
        put(2.18, 0.79);
        put(2.56, 0.78);   // close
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
        intakeTop = hardwareMap.get(DcMotor.class, "intakeTop");
        intakeBottom = hardwareMap.get(DcMotor.class, "intakeBottom");
        outtakeTop = hardwareMap.get(DcMotorEx.class, "outtakeTop");
        outtakeBottom = hardwareMap.get(DcMotorEx.class, "outtakeBottom");
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        imu = hardwareMap.get(IMU.class, "imu");

        limelight.setPollRateHz(100);
        limelight.start();
        limelight.pipelineSwitch(0);

        leftFront.setDirection(DcMotorSimple.Direction.FORWARD);
        leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);
        outtakeTop.setDirection(DcMotorEx.Direction.FORWARD);
        outtakeBottom.setDirection(DcMotorEx.Direction.FORWARD);
        intakeTop.setDirection(DcMotorSimple.Direction.FORWARD);
        intakeBottom.setDirection(DcMotorSimple.Direction.FORWARD);

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intakeBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtakeTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtakeBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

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

    // ================= DRIVE MODES =================

    protected void runArcadeDrive() {
        telemetry.addData("Drive Mode", "Arcade");
        double y = gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;
        applyDrivePowers(x, y, rx);
        updateLimelightTelemetry();
    }

    protected void runSearchMode() {
        telemetry.addData("Drive Mode", "Searching");

        if (isTargetVisible()) {
            applyDrivePowers(0, 0, 0);
        } else {
            applyDrivePowers(0, 0, 0.5);
        }
        updateLimelightTelemetry();
    }

    protected void runFieldCentricHeadingLockDrive() {
        telemetry.addData("Drive Mode", "Field-Centric Heading Lock");
        double turnCorrection = 0.0;
        LLResult result = limelight.getLatestResult();

        if (result != null && result.isValid()) {
            double targetError = result.getTx();
            telemetry.addData("target error: ", targetError);
            headingPidController.setConstants(STEER_KP, STEER_KI, STEER_KD);
            turnCorrection = Range.clip(
                    headingPidController.update(-targetError),
                    -MAX_AUTO_STEER,
                    MAX_AUTO_STEER
            );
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

        updateLimelightTelemetry();
    }

    private void applyDrivePowers(double x, double y, double rx) {
        double denominator =
                Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);

        leftFront.setPower((y + x + rx) / denominator);
        leftBack.setPower((y - x + rx) / denominator);
        rightFront.setPower((y + x - rx) / denominator);
        rightBack.setPower((y - x - rx) / denominator);
    }

    // ================= SHOOTER / MECHANISMS =================

    protected void handleMechanisms() {

        // Intake
        if (gamepad2.a){
            intakeTop.setPower(1.0);
            intakeBottom.setPower(1.0);
        }
        else if (gamepad2.b){
            intakeTop.setPower(-1.0);
            intakeBottom.setPower(-1);
        }
        else{
            intakeTop.setPower(0);
            intakeBottom.setPower(0);
        }

        // Shooter
        if (gamepad2.x) {
            double shooterPower = DEFAULT_SHOOTER_POWER;
            LLResult result = limelight.getLatestResult();

            if (result != null && result.isValid()) {
                double ta = result.getTa();
                shooterPower = getPowerFromTa(ta);
                telemetry.addData("Shooter Mode", "TA Lookup");
                telemetry.addData("TA", ta);
            } else {
                telemetry.addData("Shooter Mode", "Default Power");
            }

            shooterPower = Range.clip(shooterPower, 0.2, 1.0);

            outtakeTop.setPower(shooterPower);
            outtakeBottom.setPower(shooterPower);

            telemetry.addData("Shooter Power", shooterPower);

        } else if (gamepad2.y) {
            outtakeTop.setPower(-1.0);
            outtakeBottom.setPower(-1.0);
        }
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

        return DEFAULT_SHOOTER_POWER;
    }

    // ================= LIMELIGHT HELPERS =================

    private void updateLimelightTelemetry() {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            telemetry.addData("LL tx", "%.2f", result.getTx());
            telemetry.addData("LL ta", "%.2f", result.getTa());
        }
    }

    public boolean isTargetVisible() {
        LLResult result = limelight.getLatestResult();
        return (result != null && result.isValid());
    }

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
