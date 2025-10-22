package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import android.os.Build;
import androidx.annotation.RequiresApi;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "ThreadTeleOp", group = "Main")
public class ThreadTeleOp extends ThreadTeleLib
{
    // --- Drive Mode State Machine ---
    private enum DriveMode {
        ARCADE,
        FIELD_CENTRIC_HEADING_LOCK,
        SEARCHING_FOR_TAG // New state for auto-rotation
    }
    private DriveMode currentDriveMode = DriveMode.ARCADE;
    private boolean xWasPressedLast = false;
    private boolean yWasPressedLast = false; // For the search button
    private boolean dpadUpPressedLast = false;
    private boolean dpadDownPressedLast = false;

    private ElapsedTime loopTimer;
    double loopTime = 0.0;

    @Override
    public void init()
    {
        super.init();
        loopTimer = new ElapsedTime();
        telemetry.addLine("Ready to Start!");
        telemetry.addLine("X: Toggle Heading Lock | Y: Search for Tag");
        telemetry.update();
    }

    @RequiresApi(api = Build.VERSION_CODES.N)
    @Override
    public void loop()
    {
        double loopStartNanos = System.nanoTime();

        // --- State Machine Logic ---
        handleModeSwitching();

        // --- Execute logic based on current state ---
        switch (currentDriveMode) {
            case ARCADE:
                telemetry.addData("Mode", "Arcade Drive");
                ArcadeDrive();
                break;

            case FIELD_CENTRIC_HEADING_LOCK:
                handleTagIDSelection();
                FieldCentricHeadingLockDrive();
                // If we lose the tag in this mode, drop back to Arcade
                if (!isTargetVisible()) {
                    currentDriveMode = DriveMode.ARCADE;
                }
                break;

            case SEARCHING_FOR_TAG:
                telemetry.addData("Mode", "Searching for Tag " + TARGET_TAG_ID);
                telemetry.addData(">", "Move sticks to cancel search");
                SearchForTagDrive();
                // If the search finds the tag, switch to lock-on mode
                if (isTargetVisible()) {
                    currentDriveMode = DriveMode.FIELD_CENTRIC_HEADING_LOCK;
                }
                break;
        }

        // Run other subsystems
        claw();

        // Telemetry update
        loopTime = (System.nanoTime() - loopStartNanos) / 1e6; // Loop time in milliseconds
        telemetry.addData("Loop Time (ms)", "%.2f", loopTime);
        telemetry.update();
    }

    private void handleModeSwitching() {
        // 'X' toggles between Arcade and Heading Lock (if tag is visible)
        if (gamepad1.x && !xWasPressedLast) {
            if (currentDriveMode == DriveMode.ARCADE) {
                // Only switch to lock mode if the tag is already visible
                if (isTargetVisible()) {
                    currentDriveMode = DriveMode.FIELD_CENTRIC_HEADING_LOCK;
                }
            } else {
                // From any other mode, 'X' returns to Arcade
                currentDriveMode = DriveMode.ARCADE;
            }
        }
        xWasPressedLast = gamepad1.x;

        // 'Y' button starts the search mode
        if (gamepad1.y && !yWasPressedLast) {
            if (currentDriveMode != DriveMode.SEARCHING_FOR_TAG) {
                currentDriveMode = DriveMode.SEARCHING_FOR_TAG;
                if (isTargetVisible()) {
                    currentDriveMode = DriveMode.FIELD_CENTRIC_HEADING_LOCK;
                }
            } else {
                // If already searching, pressing Y again cancels it
                currentDriveMode = DriveMode.ARCADE;
            }
        }
        yWasPressedLast = gamepad1.y;

        // If driver moves sticks during a search, cancel it and go to arcade drive
        boolean driverInput = Math.abs(gamepad1.left_stick_y) > 0.1 ||
                Math.abs(gamepad1.left_stick_x) > 0.1 ||
                Math.abs(gamepad1.right_stick_x) > 0.1;

        if (currentDriveMode == DriveMode.SEARCHING_FOR_TAG && driverInput) {
            currentDriveMode = DriveMode.ARCADE;
        }
    }


    private void handleTagIDSelection() {
        TARGET_TAG_ID=20;
    }

    @Override
    public void stop()
    {
        super.stop();
    }
}
