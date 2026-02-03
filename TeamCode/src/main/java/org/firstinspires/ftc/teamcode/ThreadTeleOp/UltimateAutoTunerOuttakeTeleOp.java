package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.robotControl.ProperPIDFController;

@TeleOp(name = "Basic PDF Shooter Tuner")
public class UltimateAutoTunerOuttakeTeleOp extends OpMode {

    /* ================= HARDWARE ================= */
    private DcMotor outtakeBottom; // encoder motor
    private DcMotor outtakeTop;

    /* ================= PID ================= */
    private ProperPIDFController pid;

    /* ================= CONFIG ================= */
    private static final int NUM_RUNS = 3;

    private static final double TARGET_VELOCITY = 1000.0;

    private static final double F_STEP = 0.000001;
    private static final double P_STEP = 0.001;
    private static final double D_STEP = 0.00001;

    private static final double P_TOLERANCE = 50.0;
    private static final double D_TOLERANCE = 25.0;

    private static final double AVG_WINDOW = 10.0; // seconds

    /* ================= STATE ================= */
    private enum Stage { TUNE_F, TUNE_P, TUNE_D, NEXT_RUN, COMPLETE }
    private Stage stage = Stage.TUNE_F;

    private int currentRun = 0;

    /* ================= COEFFICIENTS ================= */
    private double kF = 0;
    private double kP = 0;
    private double kD = 0;

    private final double[] fRuns = new double[NUM_RUNS];
    private final double[] pRuns = new double[NUM_RUNS];
    private final double[] dRuns = new double[NUM_RUNS];

    private double avgF = 0;
    private double avgP = 0;
    private double avgD = 0;

    /* ================= VELOCITY ================= */
    private int lastEncoder = 0;
    private double lastTime = 0;

    private double actualVelocity = 0;
    private double avgVelocity = 0;

    /* ================= AVERAGING ================= */
    private double avgStartTime = 0;
    private double velocitySum = 0;
    private int velocitySamples = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        outtakeBottom = hardwareMap.get(DcMotor.class, "outtakeBottom");
        outtakeTop = hardwareMap.get(DcMotor.class, "outtakeTop");

        outtakeBottom.setDirection(DcMotorSimple.Direction.FORWARD);
        outtakeTop.setDirection(DcMotorSimple.Direction.FORWARD);

        outtakeBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeTop.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        pid = new ProperPIDFController(0, 0, 0, 0);

        lastEncoder = outtakeBottom.getCurrentPosition();
        lastTime = getRuntime();

        telemetry.addLine("Basic PDF Tuner Ready");
        telemetry.update();
    }

    @Override
    public void start() {
        pid.reset();
        resetAveraging(getRuntime());
    }

    @Override
    public void loop() {

        /* -------- VELOCITY CALC -------- */
        double now = getRuntime();
        double dt = Math.max(now - lastTime, 1e-6);
        lastTime = now;

        int pos = outtakeBottom.getCurrentPosition();
        actualVelocity = (pos - lastEncoder) / dt;
        lastEncoder = pos;

        velocitySum += actualVelocity;
        velocitySamples++;
        avgVelocity = velocitySum / velocitySamples;

        /* -------- STATE MACHINE -------- */
        switch (stage) {

            /* ========== F TUNING ========== */
            case TUNE_F:
                kF += F_STEP;
                pid.setConstants(0, 0, 0, kF);
                pid.reset();

                setPower(pid.update(TARGET_VELOCITY, actualVelocity, now));

                if (actualVelocity > 100) {
                    fRuns[currentRun] = kF;
                    avgF = average(fRuns);
                    resetAveraging(now);
                    stage = Stage.TUNE_P;
                }
                break;

            /* ========== P TUNING ========== */
            case TUNE_P:
                kP += P_STEP;
                pid.setConstants(kP, 0, 0, avgF);

                setPower(pid.update(TARGET_VELOCITY, actualVelocity, now));

                if (now - avgStartTime >= AVG_WINDOW) {
                    if (Math.abs(avgVelocity - TARGET_VELOCITY) <= P_TOLERANCE) {
                        pRuns[currentRun] = kP;
                        avgP = average(pRuns);
                        resetAveraging(now);
                        stage = Stage.TUNE_D;
                    } else {
                        resetAveraging(now);
                    }
                }
                break;

            /* ========== D TUNING ========== */
            case TUNE_D:
                kD += D_STEP;
                pid.setConstants(avgP, 0, kD, avgF);

                setPower(pid.update(TARGET_VELOCITY, actualVelocity, now));

                if (now - avgStartTime >= AVG_WINDOW) {
                    if (Math.abs(avgVelocity - TARGET_VELOCITY) <= D_TOLERANCE) {
                        dRuns[currentRun] = kD;
                        avgD = average(dRuns);
                        stage = Stage.NEXT_RUN;
                    } else {
                        resetAveraging(now);
                    }
                }
                break;

            case NEXT_RUN:
                currentRun++;
                kF = kP = kD = 0;
                pid.reset();
                resetAveraging(now);

                if (currentRun >= NUM_RUNS) stage = Stage.COMPLETE;
                else stage = Stage.TUNE_F;
                break;

            case COMPLETE:
                setPower(0);
                break;
        }

        /* -------- TELEMETRY -------- */
        telemetry.addData("Stage", stage);
        telemetry.addData("Run", currentRun + 1);
        telemetry.addData("Target Velocity", TARGET_VELOCITY);
        telemetry.addData("Actual Velocity", actualVelocity);
        telemetry.addData("Average Velocity", avgVelocity);

        telemetry.addLine("---- Live Coefficients ----");
        telemetry.addData("kF", kF);
        telemetry.addData("kP", kP);
        telemetry.addData("kD", kD);

        telemetry.addLine("---- Averaged Coefficients ----");
        telemetry.addData("Avg F", avgF);
        telemetry.addData("Avg P", avgP);
        telemetry.addData("Avg D", avgD);
        telemetry.addData("MotorPower", outtakeBottom.getPower());

        telemetry.update();
    }

    /* ================= HELPERS ================= */

    private void resetAveraging(double now) {
        avgStartTime = now;
        velocitySum = 0;
        velocitySamples = 0;
        avgVelocity = 0;
    }

    private void setPower(double power) {
        outtakeBottom.setPower(power);
    }

    private double average(double[] arr) {
        double sum = 0;
        for (double v : arr) sum += v;
        return sum / arr.length;
    }

    @Override
    public void stop() {
        setPower(0);
    }
}
