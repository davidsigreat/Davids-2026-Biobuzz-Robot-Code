package org.firstinspires.ftc.teamcode.control;

// Feedforward plus PID feedback, in volts, like Phoenix 6 VelocityVoltage and PositionVoltage:
//   volts = kS * sign + kV * velocity + kA * acceleration   (feedforward: what the motion needs)
//         + kP * error + kI * integral + kD * errorRate     (feedback: fixes what feedforward missed)
// Send the result through BatteryVoltage.toPower(), so the gains hold on any battery charge.
//
// Velocity control (flywheel): calculateVelocity(targetRpm, measuredRpm, targetRpmPerSecond, dt).
// Position control (turret, arm, slide): calculatePosition(targetPosition, measuredPosition,
// targetVelocity, targetAcceleration, dt). The velocity and acceleration come from a motion profile,
// or are 0 to just hold a position.
//
// Plain Java, so it can be tested without a robot. One controller per mechanism, since it keeps state.
public class PIDSVAController {

    // Which way kS pushes.
    public enum StaticSign {
        // The direction of the target velocity, like Phoenix UseVelocitySign. For velocity control and
        // profiled motion, where friction opposes the commanded motion.
        VELOCITY,
        // The direction of the error, like Phoenix UseClosedLoopSign. For holding a position with no
        // profile, so kS helps the last bit of error break static friction.
        ERROR
    }

    private final PIDSVAGains gains;

    // Settings. Public so they can be set once after construction.
    public StaticSign staticSign = StaticSign.VELOCITY;
    // With StaticSign.ERROR, no kS inside this error, so the output doesn't chatter at the target.
    public double staticDeadband = 0;
    // Only integrates while the error is smaller than this, so a big move doesn't wind it up.
    public double integralZone = Double.POSITIVE_INFINITY;
    // The most volts the kI term can add, so it can't wind up past what's useful.
    public double maxIntegralVolts = 2;
    // Smoothing on the error rate for kD, 0 to 1. 1 is no smoothing. Noisy sensors need less.
    public double derivativeFilter = 1;

    private double integral = 0;
    private double lastError = 0;
    private double errorRate = 0;
    private boolean hasLastError = false;

    // Each term of the last calculate(), in volts, for telemetry and tuning.
    private double feedforwardVolts = 0;
    private double proportionalVolts = 0;
    private double integralVolts = 0;
    private double derivativeVolts = 0;

    public PIDSVAController(PIDSVAGains gains) {
        this.gains = gains;
    }

    public PIDSVAGains getGains() {
        return gains;
    }

    // Velocity control: the target velocity is both the setpoint and the kV feedforward.
    public double calculateVelocity(double targetVelocity, double measuredVelocity,
                                    double targetAcceleration, double dt) {
        return calculate(targetVelocity, measuredVelocity, targetVelocity, targetAcceleration, dt);
    }

    // Position control: velocity and acceleration are the profile's, for the feedforward.
    public double calculatePosition(double targetPosition, double measuredPosition,
                                    double targetVelocity, double targetAcceleration, double dt) {
        return calculate(targetPosition, measuredPosition, targetVelocity, targetAcceleration, dt);
    }

    // The general form: feedback on (target - measured), feedforward on the given velocity and
    // acceleration. dt is the seconds since the last call.
    public double calculate(double target, double measured, double velocity, double acceleration, double dt) {
        double error = target - measured;

        double staticDirection;
        if (staticSign == StaticSign.VELOCITY) {
            staticDirection = Math.signum(velocity);
        } else {
            staticDirection = Math.abs(error) > staticDeadband ? Math.signum(error) : 0;
        }
        feedforwardVolts = gains.kS * staticDirection + gains.kV * velocity + gains.kA * acceleration;

        proportionalVolts = gains.kP * error;

        if (dt > 0) {
            if (Math.abs(error) < integralZone) {
                integral += error * dt;
            }
            if (hasLastError) {
                errorRate += derivativeFilter * ((error - lastError) / dt - errorRate);
            }
        }
        // Keep the integral where kI can't add more than maxIntegralVolts, so it can't wind up.
        if (gains.kI != 0) {
            double maxIntegral = Math.abs(maxIntegralVolts / gains.kI);
            integral = Math.max(-maxIntegral, Math.min(maxIntegral, integral));
        }
        integralVolts = gains.kI * integral;
        derivativeVolts = gains.kD * errorRate;

        lastError = error;
        hasLastError = true;
        return feedforwardVolts + proportionalVolts + integralVolts + derivativeVolts;
    }

    // Just the feedforward, for running open loop on a known motion.
    public double feedforward(double velocity, double acceleration) {
        return gains.kS * Math.signum(velocity) + gains.kV * velocity + gains.kA * acceleration;
    }

    // Clears the integral and error history. Call when the mechanism stops or the target jumps, so
    // old error doesn't carry into the next move.
    public void reset() {
        integral = 0;
        lastError = 0;
        errorRate = 0;
        hasLastError = false;
    }

    public double getFeedforwardVolts() {
        return feedforwardVolts;
    }

    public double getProportionalVolts() {
        return proportionalVolts;
    }

    public double getIntegralVolts() {
        return integralVolts;
    }

    public double getDerivativeVolts() {
        return derivativeVolts;
    }

    public double getLastError() {
        return lastError;
    }
}
