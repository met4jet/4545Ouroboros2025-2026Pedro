package org.firstinspires.ftc.teamcode.pedroPathing;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public abstract class Scoring extends OpMode
{
    double m = 2;
    private AprilTagDetection myAprilTagDetection;
    double d = myAprilTagDetection.ftcPose.y;;
    private DcMotor outTake;
    ElapsedTime timer = new ElapsedTime();

    public void runOpMode() throws InterruptedException
    {
        time = System.nanoTime();
        outTake.setPower((2 * m * d) / (Math.pow(time, 2)));
    }
}