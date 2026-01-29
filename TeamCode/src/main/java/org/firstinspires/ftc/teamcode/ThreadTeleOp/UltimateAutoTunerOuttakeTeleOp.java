package org.firstinspires.ftc.teamcode.ThreadTeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robotControl.ShooterPIDFController;

@com.qualcomm.robotcore.eventloop.opmode.TeleOp(name="Ultimate Auto Shooter Tuner")
public class UltimateAutoTunerOuttakeTeleOp extends OpMode {

    private DcMotor shooterTop, shooterBottom;
    private ShooterPIDFController shooterPID;
    private static final int NUM_RUNS = 5;
    private static final double COEFF_STEP = 0.00001;
    private static final double STARTUP_POWER = 0.5;
    private static final double POWER_TOLERANCE = 0.005;
    private static final double VELOCITY_ERROR = 2.0; // ticks/sec
    private static final double FILTER_ALPHA = 0.1;
    private static final long REST_TIME_NS = 3_000_000_000L; // 3 seconds
    private static final double MAX_SAFE_POWER = 0.75;

    private double[] fRuns = new double[NUM_RUNS];
    private double[] pRuns = new double[NUM_RUNS];
    private double[] dRuns = new double[NUM_RUNS];

    private double kF=0, kP=0, kD=0, kI=0;

    private int currentRun = 0;
    private enum Stage {STARTUP, RECORD_VELOCITY, TUNE_F, TUNE_P, TUNE_D, REST, COMPLETE}
    private Stage stage = Stage.STARTUP;

    private double motorPower = 0;
    private double filteredVelocity = 0;
    private double lastEncoder = 0;
    private long lastTime = 0;

    private double targetVelocity = 0;
    private long restStartTime = 0;
    private long recordStartTime = 0;
    private double velocitySum = 0;
    private int velocitySamples = 0;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooterTop = hardwareMap.get(DcMotor.class, "outtakeTop");
        shooterBottom = hardwareMap.get(DcMotor.class, "outtakeBottom");

        shooterTop.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterBottom.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooterBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooterTop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterPID = new ShooterPIDFController(kP, kI, kD, kF);

        lastEncoder = shooterBottom.getCurrentPosition();
        lastTime = System.nanoTime();

        for(int i=0;i<NUM_RUNS;i++){ fRuns[i]=0; pRuns[i]=0; dRuns[i]=0; }

        telemetry.addLine("Ultimate Auto Tuner Initialized");
        telemetry.update();
    }

    @Override
    public void loop() {
        long now = System.nanoTime();
        double dt = (now - lastTime)/1e9;
        lastTime = now;

        // --- Filtered velocity calculation
        double currentPos = shooterBottom.getCurrentPosition();
        double rawVel = (currentPos - lastEncoder)/dt;
        lastEncoder = currentPos;
        filteredVelocity += (rawVel - filteredVelocity)*FILTER_ALPHA;

        switch(stage){
            case STARTUP:
                // ramp to startup power
                motorPower += 0.005;
                motorPower = Math.min(motorPower, STARTUP_POWER);
                shooterTop.setPower(motorPower);
                shooterBottom.setPower(motorPower);

                if(motorPower >= STARTUP_POWER){
                    stage = Stage.RECORD_VELOCITY;
                    recordStartTime = now;
                    velocitySum = 0;
                    velocitySamples = 0;
                }
                break;

            case RECORD_VELOCITY:
                // record once per second for 10 seconds
                if(now - recordStartTime >= 1_000_000_000L){ // 1 second
                    recordStartTime += 1_000_000_000L; // increment by 1 second
                    velocitySum += filteredVelocity;
                    velocitySamples++;
                }

                // Hold fixed power, no PID used
                motorPower = STARTUP_POWER;
                shooterTop.setPower(motorPower);
                shooterBottom.setPower(motorPower);

                if(velocitySamples >= 10){
                    // compute target velocity
                    targetVelocity = velocitySum/velocitySamples;

                    // reset everything for PID tuning
                    motorPower = 0;
                    shooterTop.setPower(0);
                    shooterBottom.setPower(0);
                    kF = kP = kD = 0;
                    shooterPID.reset();

                    stage = Stage.TUNE_F;
                }
                break;

            case TUNE_F:
                shooterPID.setConstants(kP, kI, kD, kF);
                double outF = shooterPID.update(targetVelocity, filteredVelocity);
                motorPower = Range.clip(outF, 0, 1);
                if(motorPower > MAX_SAFE_POWER){ restartRun("F"); break; }
                shooterTop.setPower(motorPower);
                shooterBottom.setPower(motorPower);

                kF += COEFF_STEP;
                if(Math.abs(filteredVelocity-targetVelocity)<VELOCITY_ERROR &&
                        Math.abs(motorPower-STARTUP_POWER)<POWER_TOLERANCE){
                    fRuns[currentRun] = kF;
                    stage = Stage.TUNE_P;
                    motorPower = 0;
                    shooterTop.setPower(0);
                    shooterBottom.setPower(0);
                }
                break;

            case TUNE_P:
                shooterPID.setConstants(kP, kI, kD, kF);
                double outP = shooterPID.update(targetVelocity, filteredVelocity);
                motorPower = Range.clip(outP, 0, 1);
                if(motorPower > MAX_SAFE_POWER){ restartRun("P"); break; }
                shooterTop.setPower(motorPower);
                shooterBottom.setPower(motorPower);

                kP += COEFF_STEP;
                if(Math.abs(filteredVelocity-targetVelocity)<VELOCITY_ERROR &&
                        Math.abs(motorPower-STARTUP_POWER)<POWER_TOLERANCE){
                    pRuns[currentRun] = kP;
                    stage = Stage.TUNE_D;
                    motorPower = 0;
                    shooterTop.setPower(0);
                    shooterBottom.setPower(0);
                }
                break;

            case TUNE_D:
                shooterPID.setConstants(kP, kI, kD, kF);
                double outD = shooterPID.update(targetVelocity, filteredVelocity);
                motorPower = Range.clip(outD, 0, 1);
                if(motorPower > MAX_SAFE_POWER){ restartRun("D"); break; }
                shooterTop.setPower(motorPower);
                shooterBottom.setPower(motorPower);

                kD += COEFF_STEP;
                if(Math.abs(filteredVelocity-targetVelocity)<VELOCITY_ERROR &&
                        Math.abs(motorPower-STARTUP_POWER)<POWER_TOLERANCE){
                    dRuns[currentRun] = kD;
                    stage = Stage.REST;
                    motorPower = 0;
                    shooterTop.setPower(0);
                    shooterBottom.setPower(0);
                    restStartTime = now;
                }
                break;

            case REST:
                if(Math.abs(filteredVelocity)<0.5){
                    if(now - restStartTime >= REST_TIME_NS){
                        currentRun++;
                        if(currentRun>=NUM_RUNS) stage = Stage.COMPLETE;
                        else stage = Stage.STARTUP;
                    }
                } else {
                    restStartTime = now; // reset timer if wheel moves
                }
                break;

            case COMPLETE:
                shooterTop.setPower(0);
                shooterBottom.setPower(0);
                break;
        }

        // --- Telemetry
        telemetry.addData("Stage", stage);
        telemetry.addData("Motor Power", motorPower);
        telemetry.addData("Filtered Velocity", filteredVelocity);
        telemetry.addData("Target Velocity", targetVelocity);
        telemetry.addLine("Run\tF\tP\tD");
        for(int i=0;i<NUM_RUNS;i++){
            telemetry.addData("%d", String.format("%d\t%.6f\t%.6f\t%.6f", i+1, fRuns[i], pRuns[i], dRuns[i]));
        }
        telemetry.addData("Avg F",average(fRuns));
        telemetry.addData("Avg P",average(pRuns));
        telemetry.addData("Avg D",average(dRuns));
        telemetry.update();
    }

    private void restartRun(String coeff){
        telemetry.addData("Warning", coeff+" exceeded MAX_SAFE_POWER! Restarting run "+(currentRun+1));
        telemetry.update();
        motorPower = 0;
        shooterTop.setPower(0);
        shooterBottom.setPower(0);
        kF = kP = kD = 0;
        shooterPID.reset();
        stage = Stage.STARTUP;
    }

    private double average(double[] arr){
        double sum = 0;
        int count = 0;
        for(double v: arr){
            if(v>0){ sum+=v; count++; }
        }
        return count>0 ? sum/count : 0;
    }

    @Override
    public void stop(){
        shooterTop.setPower(0);
        shooterBottom.setPower(0);
    }
}
