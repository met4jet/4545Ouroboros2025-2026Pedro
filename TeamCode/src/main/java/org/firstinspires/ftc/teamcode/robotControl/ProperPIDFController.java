package org.firstinspires.ftc.teamcode.robotControl;

import com.qualcomm.robotcore.util.Range;

public class ProperPIDFController {

    private double kP, kI, kD, kF;
    private double integralSum = 0;
    private double lastError = 0;
    private double lastTime = 0;

    private double maxIntegral = 0.5;

    public ProperPIDFController(double kP, double kI, double kD, double kF){
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    public void setConstants(double kP, double kI, double kD, double kF){
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    public void setMaxIntegral(double maxIntegral){
        this.maxIntegral = maxIntegral;
    }

    public void reset(){
        integralSum = 0;
        lastError = 0;
        lastTime = 0;
    }

    /**
     * @param targetVelocity desired wheel ticks/sec
     * @param actualVelocity filtered wheel ticks/sec
     * @param now current time in seconds (use runtime.seconds())
     * @return power in 0..1
     */
    public double update(double targetVelocity, double actualVelocity, double now){
        double error = targetVelocity - actualVelocity;

        // dt
        double dt = (lastTime == 0) ? 0.02 : (now - lastTime);
        lastTime = now;

        // Integral (anti-windup)
        integralSum += error * dt;
        integralSum = Range.clip(integralSum, -maxIntegral, maxIntegral);

        // Derivative
        double derivative = (error - lastError) / Math.max(dt, 1e-6);
        lastError = error;

        // PIDF output
        double output = kF * targetVelocity + kP * error + kI * integralSum + kD * derivative;

        // Clamp output to motor power range
        output = Range.clip(output, 0, 1);

        return output;
    }
}
