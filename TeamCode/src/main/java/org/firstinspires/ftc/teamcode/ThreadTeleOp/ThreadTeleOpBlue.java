package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "ThreadTeleOpBlue", group = "Main")
public class ThreadTeleOpBlue extends ThreadTeleLibBlue {

    private enum DriveMode { ARCADE, SEARCHING, FIELD_CENTRIC_HEADING_LOCK }
    private DriveMode currentDriveMode = DriveMode.ARCADE;
    private boolean yWasPressedLast = false;
    private boolean xWasPressedLast = false;

    @Override
    public void init() {
        super.init();
        telemetry.addLine("Y: Search | X: Field-Centric | B: Arcade");
        telemetry.update();
    }

    @Override
    public void loop() {
        handleModeSwitching();

        switch (currentDriveMode) {
            case ARCADE:
                runArcadeDrive();
                break;
            case SEARCHING:
                runSearchMode();
                if (isTargetVisible()) {currentDriveMode = DriveMode.FIELD_CENTRIC_HEADING_LOCK;}
                break;
            case FIELD_CENTRIC_HEADING_LOCK:
                runFieldCentricHeadingLockDrive();
                break;
        }

        handleMechanisms();
        telemetry.update();
    }

    private void handleModeSwitching() {
        if (gamepad1.y && !yWasPressedLast) {
            currentDriveMode = DriveMode.SEARCHING;
        }
        if (gamepad1.x && !xWasPressedLast) {
            currentDriveMode = DriveMode.FIELD_CENTRIC_HEADING_LOCK;
        }
        if (gamepad1.b) { // Allow 'B' to always return to Arcade
            currentDriveMode = DriveMode.ARCADE;
        }
        yWasPressedLast = gamepad1.y;
        xWasPressedLast = gamepad1.x;
    }

    @Override
    public void stop() {
        super.stop();
    }
}
