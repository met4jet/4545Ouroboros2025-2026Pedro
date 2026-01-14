package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

@Configurable
public abstract class OuttakeTunerTeleLib extends OpMode {

    // --- Hardware Devices ---
    protected DcMotorEx intake, outtake;

    public static double OUTTAKE_VELOCITY = 1;
    double integralSum = 0;
    double Kp = 0;
    double Ki = 0;
    double Kd = 0;
    double Kf = 0;
    ElapsedTime timer = new ElapsedTime();
    private double lastError = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        intake = hardwareMap.get(DcMotorEx.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");

        double power = PIDControl(1000, outtake.getVelocity());
        outtake.setPower(power);

        outtake.setDirection(DcMotorEx.Direction.REVERSE);

        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        outtake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Robot Initialized Successfully");
        telemetry.update();
    }

    public double PIDControl(double reference, double state)
    {
        double error = reference - state;
        integralSum += error * timer.seconds();
        double derivative = (error - lastError) / timer.seconds();
        lastError = error;

        timer.reset();

        double output = (error * Kp) + (derivative * Kd) + (integralSum * Ki) + (reference * Kf);
        return output;
    }

    protected void outtake(){
        if (timer.seconds() == 3)
        {
            outtake.setVelocity(0);
        }
        else
        {
            outtake.setVelocity(0.1);
        }
    }

    protected void intake(){
        if(timer.seconds() == 3){
            intake.setVelocity(1);
        } else if(gamepad2.b){
            intake.setVelocity(-1);
        } else {
            intake.setVelocity(0);
        }
    }

    @Override
    public void stop() {
        intake.setVelocity(0);
        outtake.setVelocity(0);
        telemetry.addLine("Robot Stopped");
        telemetry.update();
    }
}