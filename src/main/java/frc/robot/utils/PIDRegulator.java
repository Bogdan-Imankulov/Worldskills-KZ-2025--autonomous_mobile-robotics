package frc.robot.utils;

import edu.wpi.first.wpilibj.Sendable;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SendableBuilder;

public class PIDRegulator implements Sendable {
    private double kp;
    private final double kd;
    private final double ki;


    private double error = 0;
    private double prevError = 0;
    private double integral = 0;
    private double lastTimestamp = Timer.getFPGATimestamp();
    private double derivative;

    private double pidValue = 0;

    public PIDRegulator(double kp, double ki, double kd) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
    }

    /**
     * Calculates the PID output given a target (setpoint) and actual (measurement) value.
     * Uses time-based integral and derivative terms.
     */


    public double calculatePID(double targetValue, double actualValue) {
        double now = Timer.getFPGATimestamp();
        double dt = now - lastTimestamp;
        if (dt <= 0 || dt > 1.0) { // guard against bad timestamps
            dt = 0.02; // default to 20ms typical loop time
        }

        prevError = error;
        error = targetValue - actualValue;

        // Integral with simple anti-windup via clamping
        integral += error * dt;
        // Optionally clamp integral to avoid windup
        double integralMax = 1e6; // large default; adjust externally if needed
        if (integral > integralMax) integral = integralMax;
        if (integral < -integralMax) integral = -integralMax;

        // Derivative term based on error rate
        derivative = (error - prevError) / dt;

        pidValue = (kp * error) + (ki * integral) + (kd * derivative);

        lastTimestamp = now;

        return pidValue;
    }

    /** Resets the integrator and derivative history. */
    public void reset() {
        integral = 0;
        prevError = 0;
        error = 0;
        lastTimestamp = Timer.getFPGATimestamp();
        pidValue = 0;
    }

    public double getError() {
        return error;
    }

    @Override
    public void initSendable(SendableBuilder builder) {
        builder.addDoubleProperty("Kp ", () -> this.kp, (kp) -> {});
        builder.addDoubleProperty("Ki ", () -> this.ki, (ki) -> {});
        builder.addDoubleProperty("Kd ", () -> this.kd, (kd) -> {});
        builder.addDoubleProperty("error ", () -> this.error, (error) -> {});
        builder.addDoubleProperty("integral ", () -> this.integral, (i) -> {});
        builder.addDoubleProperty("pidValue ", () -> this.pidValue, (double pid) -> {});
    }

    @Override
    public String toString() {
        return String.format("Kp = %.2f | ki = %.2f | kd = %f\nError = %.2f | Integral = %.2f | PIDValue = %.2f", kp, ki, pidValue, error, integral, pidValue);
    }
}