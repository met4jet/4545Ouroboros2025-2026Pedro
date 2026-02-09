package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Outtake Tuner TeleOp", group = "Tuning")
@Configurable
public class OuttakeTunerTeleOp extends OpMode {

    // ================= HARDWARE =================
    private DcMotorEx outtakeTop;
    private DcMotorEx outtakeBottom;

    // ================= TARGET =================
    public static double TARGET_VELOCITY = 800; // ticks/sec

    // ================= TOP PIDF =================
    public static double TOP_kP = 10.0;
    public static double TOP_kI = 0.0;
    public static double TOP_kD = 0.0;
    public static double TOP_kF = 13.0;

    // ================= BOTTOM PIDF =================
    public static double BOT_kP = 10.0;
    public static double BOT_kI = 0.0;
    public static double BOT_kD = 0.0;
    public static double BOT_kF = 13.0;

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        outtakeTop = hardwareMap.get(DcMotorEx.class, "outtakeTop");
        outtakeBottom = hardwareMap.get(DcMotorEx.class, "outtakeBottom");

        // ================= MOTOR SETUP =================
        outtakeTop.setDirection(DcMotorSimple.Direction.FORWARD);
        outtakeBottom.setDirection(DcMotorSimple.Direction.FORWARD);

        outtakeTop.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        outtakeBottom.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

        outtakeTop.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        outtakeBottom.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        telemetry.addLine("Outtake Tuner Initialized (Built-in PIDF)");
        telemetry.update();
    }

    @Override
    public void loop() {

        // ================= APPLY PIDF =================
        outtakeTop.setVelocityPIDFCoefficients(
                TOP_kP, TOP_kI, TOP_kD, TOP_kF
        );

        outtakeBottom.setVelocityPIDFCoefficients(
                BOT_kP, BOT_kI, BOT_kD, BOT_kF
        );

        boolean shooterEnabled = gamepad1.x;

        if (shooterEnabled) {
            outtakeTop.setVelocity(TARGET_VELOCITY);
            outtakeBottom.setVelocity(TARGET_VELOCITY);
        } else {
            outtakeTop.setPower(0);
            outtakeBottom.setPower(0);
        }

        // ================= TELEMETRY =================
        telemetry.addData("Shooter Enabled", shooterEnabled);

        telemetry.addData("Target Velocity", TARGET_VELOCITY);

        telemetry.addLine("---- TOP OUTTAKE ----");
        telemetry.addData("Actual Top Velocity", outtakeTop.getVelocity());
        telemetry.addData("kP", TOP_kP);
        telemetry.addData("kI", TOP_kI);
        telemetry.addData("kD", TOP_kD);
        telemetry.addData("kF", TOP_kF);

        telemetry.addLine("---- BOTTOM OUTTAKE ----");
        telemetry.addData("Actual Bottom Velocity", outtakeBottom.getVelocity());
        telemetry.addData("kP", BOT_kP);
        telemetry.addData("kI", BOT_kI);
        telemetry.addData("kD", BOT_kD);
        telemetry.addData("kF", BOT_kF);

        telemetry.update();
    }

    @Override
    public void stop() {
        outtakeTop.setPower(0);
        outtakeBottom.setPower(0);
    }
}
