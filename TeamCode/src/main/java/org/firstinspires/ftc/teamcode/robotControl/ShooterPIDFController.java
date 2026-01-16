package org.firstinspires.ftc.teamcode.robotControl;

import com.qualcomm.robotcore.util.Range;

public class ShooterPIDFController {

    private double kP, kI, kD, kF;
    private double lastError = 0;
    private double integralSum = 0;

    private double maxIntegral = 0.5; // prevent windup
    private double lastVelocity = 0;

    public ShooterPIDFController(double kP, double kI, double kD, double kF){
        this.kP = kP; this.kI = kI; this.kD = kD; this.kF = kF;
    }

    public void setConstants(double kP, double kI, double kD, double kF){
        this.kP = kP; this.kI = kI; this.kD = kD; this.kF = kF;
    }

    /**
     * Safe instantaneous PIDF calculation
     * @param targetVelocity desired wheel ticks/sec
     * @param actualVelocity filtered wheel ticks/sec
     * @return power in 0-1
     */
    public double update(double targetVelocity, double actualVelocity){
        double error = targetVelocity - actualVelocity;

        // Integral with anti-windup
        integralSum += error * 0.02; // assume loop ~20ms
        integralSum = Range.clip(integralSum, -maxIntegral, maxIntegral);

        double derivative = (error - lastError)/0.02;
        lastError = error;

        double output = kF * targetVelocity + kP*error + kI*integralSum + kD*derivative;

        // Clip to safe motor power
        output = Range.clip(output, 0, 1);

        lastVelocity = actualVelocity;
        return output;
    }

    public void reset(){
        integralSum = 0;
        lastError = 0;
        lastVelocity = 0;
    }
}
