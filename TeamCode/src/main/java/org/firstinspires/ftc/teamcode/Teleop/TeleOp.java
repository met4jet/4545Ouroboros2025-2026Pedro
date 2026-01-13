package org.firstinspires.ftc.teamcode.Teleop;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp
public class TeleOp extends TeleLib
{
    @Override
    public void loop()
    {
        ArcadeDrive();
        testMotors();
    }

    @Override
    public void kill()
    {
        stop();
    }
}