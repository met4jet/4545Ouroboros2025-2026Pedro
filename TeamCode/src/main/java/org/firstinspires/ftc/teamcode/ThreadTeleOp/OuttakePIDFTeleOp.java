package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;

@Config
@TeleOp(name = "Outtake PIDF Tuner (Solvers)", group = "Tuning")
public class OuttakePIDFTeleOp extends OpMode {

    /* =======================
       Dashboard Tunables
       ======================= */

    // Bottom wheel PIDF
    public static double BOTTOM_kP = 0.028;
    public static double BOTTOM_kI = 0.0;
    public static double BOTTOM_kD = 0.000032;
    public static double BOTTOM_kF = 0.000025;

    // Top wheel PIDF
    public static double TOP_kP = 0.025;
    public static double TOP_kI = 0.0;
    public static double TOP_kD = 0.00000025;
    public static double TOP_kF = 0.000022;

    // Target velocities (ticks per second)
    public static double BOTTOM_TARGET_VELOCITY = 500.0;
    public static double TOP_TARGET_VELOCITY = 500.0;

    /* =======================
       Hardware
       ======================= */

    private DcMotorEx outtakeBottom;
    private DcMotorEx outtakeTop;

    /* =======================
       Solvers PID Controllers
       ======================= */

    private PIDFController bottomController;
    private PIDFController topController;

    /* =======================
       Init
       ======================= */

    @Override
    public void init() {

        outtakeBottom = hardwareMap.get(DcMotorEx.class, "outtakeBottom");
        outtakeTop = hardwareMap.get(DcMotorEx.class, "outtakeTop");

        outtakeBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeTop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        outtakeBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Create PIDF controllers
        bottomController = new PIDFController(BOTTOM_kP, BOTTOM_kI, BOTTOM_kD, BOTTOM_kF);
        topController = new PIDFController(TOP_kP, TOP_kI, TOP_kD, TOP_kF);

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    /* =======================
       Loop
       ======================= */

    @Override
    public void loop() {

        // Update gains live from Dashboard
        bottomController.setPIDF(BOTTOM_kP, BOTTOM_kI, BOTTOM_kD, BOTTOM_kF);
        topController.setPIDF(TOP_kP, TOP_kI, TOP_kD, TOP_kF);

        double bottomVelocity = outtakeBottom.getVelocity();
        double topVelocity = outtakeTop.getVelocity();

        /* =======================
           Bottom Wheel Control (gamepad A)
           ======================= */
        if (gamepad1.a) {

            double bottomPower = bottomController.calculate(
                    bottomVelocity,
                    BOTTOM_TARGET_VELOCITY
            );

            bottomPower = Range.clip(bottomPower, -1.0, 1.0);
            outtakeBottom.setPower(bottomPower);

        } else {
            outtakeBottom.setPower(0.0);
            bottomController.reset(); // prevent windup
        }

        /* =======================
           Top Wheel Control (gamepad B)
           ======================= */
        if (gamepad1.b) {

            double topPower = topController.calculate(
                    topVelocity,
                    TOP_TARGET_VELOCITY
            );

            topPower = Range.clip(topPower, -1.0, 1.0);
            outtakeTop.setPower(topPower);

        } else {
            outtakeTop.setPower(0.0);
            topController.reset(); // prevent windup
        }

        /* =======================
           Telemetry
           ======================= */

        telemetry.addLine("===== BOTTOM OUTTAKE =====");
        telemetry.addData("Bottom Target Velocity", BOTTOM_TARGET_VELOCITY);
        telemetry.addData("Bottom Actual Velocity", bottomVelocity);
        telemetry.addData("Bottom Applied Power", outtakeBottom.getPower());

        telemetry.addLine();

        telemetry.addLine("===== TOP OUTTAKE =====");
        telemetry.addData("Top Target Velocity", TOP_TARGET_VELOCITY);
        telemetry.addData("Top Actual Velocity", topVelocity);
        telemetry.addData("Top Applied Power", outtakeTop.getPower());
        telemetry.update();
    }
}
