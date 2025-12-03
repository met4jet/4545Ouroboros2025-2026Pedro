package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Autonomous(name = "Simple Drive Auto", group = "Autonomous")
public class SimpleDriveAuto extends LinearOpMode {

    // --- Hardware Devices ---
    private DcMotor leftFront, leftBack, rightFront, rightBack;

    @Override
    public void runOpMode() {
        // --- Hardware Mapping ---
        leftFront = hardwareMap.get(DcMotor.class, "leftFront");
        leftBack = hardwareMap.get(DcMotor.class, "leftBack");
        rightFront = hardwareMap.get(DcMotor.class, "rightFront");
        rightBack = hardwareMap.get(DcMotor.class, "rightBack");

        // --- Motor & Sensor Configuration ---
        // A standard mecanum drive configuration has the motors on one side reversed.
        leftFront.setDirection(DcMotorSimple.Direction.REVERSE);
        leftBack.setDirection(DcMotorSimple.Direction.FORWARD);
        rightFront.setDirection(DcMotorSimple.Direction.FORWARD);
        rightBack.setDirection(DcMotorSimple.Direction.REVERSE);

        // --- Wait for the game to start (driver presses PLAY) ---
        telemetry.addLine("Ready to drive backwards for 5 seconds!");
        telemetry.update();
        waitForStart();

        // --- Autonomous Actions ---
        if (opModeIsActive()) {
            // Set all motors to drive backwards at 0.3 power.
            // Negative power makes the robot drive backwards with this configuration.
            double driveSpeed = -0.3;
            leftFront.setPower(driveSpeed);
            leftBack.setPower(driveSpeed);
            rightFront.setPower(driveSpeed);
            rightBack.setPower(driveSpeed);

            // Wait for 5 seconds
            sleep(1200);

            // Stop all motors
            leftFront.setPower(0);
            leftBack.setPower(0);
            rightFront.setPower(0);
            rightBack.setPower(0);
        }
    }
}
