//package org.firstinspires.ftc.teamcode.ThreadTeleOp;
//
//import com.acmerobotics.dashboard.FtcDashboard;
//import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
//import com.bylazar.configurables.annotations.Configurable;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
//import com.qualcomm.robotcore.util.Range;
//
//import org.firstinspires.ftc.teamcode.robotControl.ShooterPIDFController;
//
//@Configurable
//public abstract class OuttakeTunerTeleLib extends OpMode {
//
//    protected DcMotorEx outtakeLeft, outtakeRight;
//
//    public static double kP = 0.0025;
//    public static double kI = 0.00002;
//    public static double kD = 0.0001;
//    public static double kF = 0.0005;
//
//    public static double TARGET_VELOCITY = 1500; // ticks/sec
//    public static double VELOCITY_FILTER_ALPHA = 0.2;
//
//    private double filteredVelocity = 0;
//
//    protected ShooterPIDController shooterPID;
//
//    @Override
//    public void init() {
//
//        telemetry = new MultipleTelemetry(
//                telemetry,
//                FtcDashboard.getInstance().getTelemetry()
//        );
//
//        outtakeLeft = hardwareMap.get(DcMotorEx.class, "outtakeLeft");
//        outtakeRight = hardwareMap.get(DcMotorEx.class, "outtakeRight");
//
//        outtakeLeft.setDirection(DcMotorSimple.Direction.REVERSE);
//        outtakeRight.setDirection(DcMotorSimple.Direction.FORWARD);
//
//        outtakeLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//        outtakeRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
//
//        outtakeLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//        outtakeRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
//
//        shooterPID = new ShooterPIDController(10);
//    }
//
//    @Override
//    public void loop() {
//
//        shooterPID.setConstants(kP, kI, kD, kF);
//
//        double rawVelocity = outtakeRight.getVelocity();
//        filteredVelocity += (rawVelocity - filteredVelocity) * VELOCITY_FILTER_ALPHA;
//
//        double power = shooterPID.update(TARGET_VELOCITY, filteredVelocity);
//        power = Range.clip(power, 0, 1);
//
//        outtakeLeft.setPower(power);
//        outtakeRight.setPower(power);
//
//        telemetry.addData("Target Velocity (ticks/sec)", TARGET_VELOCITY);
//        telemetry.addData("Raw Velocity", rawVelocity);
//        telemetry.addData("Filtered Velocity", filteredVelocity);
//        telemetry.addData("Motor Power", power);
//        telemetry.update();
//    }
//
//    @Override
//    public void stop() {
//        outtakeLeft.setPower(0);
//        outtakeRight.setPower(0);
//    }
//}