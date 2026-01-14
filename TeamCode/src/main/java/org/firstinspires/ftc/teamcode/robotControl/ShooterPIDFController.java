package org.firstinspires.ftc.teamcode.robotControl;

import com.qualcomm.robotcore.util.ElapsedTime;

public class ShooterPIDFController {

    private double kP, kI, kD, kF;

    private double integralSum = 0;
    private double lastError = 0;

    private final ElapsedTime timer = new ElapsedTime();

    public ShooterPIDFController(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        timer.reset();
    }

    public void setCoefficients(double kP, double kI, double kD, double kF) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
    }

    public double calculate(double targetVelocity, double currentVelocity) {

        double error = targetVelocity - currentVelocity;

        double deltaTime = timer.seconds();
        timer.reset();

        if (deltaTime <= 0) deltaTime = 1e-6;

        integralSum += error * deltaTime;
        double derivative = (error - lastError) / deltaTime;

        lastError = error;

        return (kP * error)
                + (kI * integralSum)
                + (kD * derivative)
                + (kF * targetVelocity);
    }

    public void reset() {
        integralSum = 0;
        lastError = 0;
        timer.reset();
    }
}
