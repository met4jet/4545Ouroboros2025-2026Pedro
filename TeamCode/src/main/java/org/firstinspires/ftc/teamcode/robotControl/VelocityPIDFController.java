package org.firstinspires.ftc.teamcode.robotControl;

import com.qualcomm.robotcore.util.ElapsedTime;

public class VelocityPIDFController {

    private double kP, kI, kD, kF;
    private double integralSum = 0;
    private double lastVelocity = 0;
    private double maxIntegral = 500;

    private final ElapsedTime timer = new ElapsedTime();

    public VelocityPIDFController(double p, double i, double d, double f) {
        setPIDF(p, i, d, f);
        timer.reset();
    }

    public void setPIDF(double p, double i, double d, double f) {
        this.kP = p;
        this.kI = i;
        this.kD = d;
        this.kF = f;
    }

    public double update(double targetVelocity, double currentVelocity) {
        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0) dt = 1e-3;

        double error = targetVelocity - currentVelocity;

        integralSum += error * dt;
        integralSum = Math.max(-maxIntegral, Math.min(maxIntegral, integralSum));

        double derivative = -(currentVelocity - lastVelocity) / dt;
        lastVelocity = currentVelocity;

        return (kP * error) + (kI * integralSum) + (kD * derivative) + (kF * targetVelocity);
    }

    public void reset() {
        integralSum = 0;
        lastVelocity = 0;
        timer.reset();
    }
}