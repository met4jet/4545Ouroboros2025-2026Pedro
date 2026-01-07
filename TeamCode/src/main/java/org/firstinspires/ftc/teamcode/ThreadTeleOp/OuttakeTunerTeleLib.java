package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Configurable
public abstract class OuttakeTunerTeleLib extends OpMode {

    // --- Hardware Devices ---
    protected DcMotor intake, outtake;

    public static double OUTTAKE_POWER;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");

        outtake.setDirection(DcMotorEx.Direction.REVERSE);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Robot Initialized Successfully");
        telemetry.update();
    }

    protected void outtake(){
        if(gamepad2.x){
            outtake.setPower(OUTTAKE_POWER);
        } else if (gamepad2.y){
            outtake.setPower(-1);
        } else{
            outtake.setPower(0);
        }
    }

    protected void intake(){
        if(gamepad2.a){
            intake.setPower(1);
        } else if(gamepad2.b){
            intake.setPower(-1);
        } else {
            intake.setPower(0);
        }
    }

    @Override
    public void stop() {
        intake.setPower(0);
        outtake.setPower(0);
        telemetry.addLine("Robot Stopped");
        telemetry.update();
    }
}