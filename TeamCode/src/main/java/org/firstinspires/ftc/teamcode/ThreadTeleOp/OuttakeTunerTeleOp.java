package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "OuttakeTuner", group = "Main")
public class OuttakeTunerTeleOp extends OuttakeTunerTeleLib { @Override
    public void loop() {
        outtake();
        intake();
    }
    @Override
    public void stop() {
        super.stop();
    }
}
