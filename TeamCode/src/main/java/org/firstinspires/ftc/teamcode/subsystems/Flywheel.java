package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;

import io.github.davidsigreat.volta.BatteryVoltage;
import io.github.davidsigreat.volta.PIDSVAController;
import io.github.davidsigreat.volta.VoltageMotor;
import io.github.davidsigreat.volta.configs.VoltageMotorConfig;
import io.github.davidsigreat.volta.controls.DutyCycleOut;
import io.github.davidsigreat.volta.controls.NeutralOut;
import io.github.davidsigreat.volta.controls.VelocityVoltage;
import io.github.davidsigreat.volta.controls.VoltageOut;

// Bang-bang plus velocity control in volts, with Volta: full power when far below the target RPM,
// coasting when far above it, and VelocityVoltage with RobotConstants.FLYWHEEL_GAINS within
// FLYWHEEL_BANG_BANG_RPM of it. Coasts when stopped.
public class Flywheel {
    private final VoltageMotor motor;
    private final VoltageMotorConfig config = new VoltageMotorConfig();
    // Reused every loop, so nothing is allocated.
    private final DutyCycleOut fullPowerRequest = new DutyCycleOut(1);
    private final VelocityVoltage velocityRequest = new VelocityVoltage(0);
    private final NeutralOut stopRequest = new NeutralOut();
    private final VoltageOut voltsRequest = new VoltageOut(0);
    private double targetRpm = 0;

    public Flywheel(HardwareMap hardwareMap) {
        // Only the left motor has an encoder, so it leads.
        DcMotorEx leftMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.FLYWHEEL_LEFT_NAME);
        DcMotorEx rightMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.FLYWHEEL_RIGHT_NAME);
        leftMotor.setDirection(RobotConstants.FLYWHEEL_LEFT_DIRECTION);
        rightMotor.setDirection(RobotConstants.FLYWHEEL_RIGHT_DIRECTION);

        config.feedback.velocityPerTickPerSecond = 60 / RobotConstants.FLYWHEEL_TICKS_PER_REV;
        // COAST so the wheel spins down on its own instead of braking against the motor.
        config.motorOutput.neutralMode = RobotConstants.FLYWHEEL_NEUTRAL_MODE;
        // Never driven backwards: it coasts down instead.
        config.motorOutput.peakReverseVolts = 0;
        applyConstants();
        motor = new VoltageMotor(new BatteryVoltage(hardwareMap), config, leftMotor, rightMotor);
    }

    // Copies the Panels-tunable constants into the config, so edits apply live.
    private void applyConstants() {
        config.slot0 = RobotConstants.FLYWHEEL_GAINS;
        config.motorOutput.powerDeadband = RobotConstants.FLYWHEEL_POWER_DEADBAND;
        config.closedLoop.derivativeFilter = RobotConstants.FLYWHEEL_D_FILTER;
        config.maxLoopSeconds = RobotConstants.MAX_LOOP_SECONDS;
    }

    public void setTargetRpm(double rpm) {
        targetRpm = rpm;
    }

    public void stop() {
        targetRpm = 0;
    }

    // Call once per loop.
    public void update() {
        applyConstants();
        if (targetRpm <= 0) {
            motor.set(stopRequest);
        } else {
            double error = targetRpm - getRpm();
            if (error > RobotConstants.FLYWHEEL_BANG_BANG_RPM) {
                // Far below: full power, whatever the battery.
                motor.set(fullPowerRequest);
            } else if (error < -RobotConstants.FLYWHEEL_BANG_BANG_RPM) {
                // Far above: coast down, since the wheel is never driven backwards.
                motor.set(stopRequest);
            } else {
                motor.set(velocityRequest.withVelocity(targetRpm));
            }
        }
        motor.update();
    }

    // Skips the control loop, for measuring the gains. Call once per loop instead of update().
    public void runAtVolts(double volts) {
        targetRpm = 0;
        applyConstants();
        motor.set(voltsRequest.withOutput(volts));
        motor.update();
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getRpm() {
        return motor.getVelocity();
    }

    public double getPower() {
        return motor.getPower();
    }

    // The volts the loop asked for, before dividing by the battery.
    public double getVolts() {
        return motor.getVolts();
    }

    public double getBatteryVoltage() {
        return motor.getBattery().get();
    }

    // The controller, for showing each term (feedforward, P, I, D) on telemetry while tuning.
    public PIDSVAController getController() {
        return motor.getController();
    }

    public boolean atSpeed() {
        return targetRpm > 0 && Math.abs(getRpm() - targetRpm) <= RobotConstants.FLYWHEEL_RPM_TOLERANCE;
    }

    public Command spinUpCommand(double rpm) {
        return Commands.instant(() -> setTargetRpm(rpm)).requiring(this);
    }

    public Command stopCommand() {
        return Commands.instant(this::stop).requiring(this);
    }

    public Command toggleCommand(double rpm) {
        return Commands.instant(() -> setTargetRpm(targetRpm > 0 ? 0 : rpm)).requiring(this);
    }
}
