package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.control.BatteryVoltage;
import org.firstinspires.ftc.teamcode.control.PIDSVAController;
import org.firstinspires.ftc.teamcode.control.VoltageMotor;

// Motion Magic Velocity in volts: ramps to the target RPM at FLYWHEEL_RAMP_RPM_PER_SECOND with
// RobotConstants.FLYWHEEL_GAINS, and coasts when stopped.
public class Flywheel {
    private final VoltageMotor motor;
    private double targetRpm = 0;

    public Flywheel(HardwareMap hardwareMap) {
        // Only the left motor has an encoder, so it leads.
        DcMotorEx leftMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.FLYWHEEL_LEFT_NAME);
        DcMotorEx rightMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.FLYWHEEL_RIGHT_NAME);
        leftMotor.setDirection(RobotConstants.FLYWHEEL_LEFT_DIRECTION);
        rightMotor.setDirection(RobotConstants.FLYWHEEL_RIGHT_DIRECTION);

        motor = new VoltageMotor(new BatteryVoltage(hardwareMap), RobotConstants.FLYWHEEL_GAINS,
                leftMotor, rightMotor);
        motor.velocityPerTickPerSecond = 60 / RobotConstants.FLYWHEEL_TICKS_PER_REV;
        // FLOAT so the wheel spins down on its own instead of braking against the motor.
        motor.neutralMode = RobotConstants.FLYWHEEL_ZERO_POWER;
        // Never driven backwards: it coasts down instead.
        motor.peakReverseVolts = 0;
    }

    public void setTargetRpm(double rpm) {
        targetRpm = rpm;
    }

    public void stop() {
        targetRpm = 0;
    }

    // Call once per loop.
    public void update() {
        // Read each loop, so Panels edits apply live.
        motor.powerDeadband = RobotConstants.FLYWHEEL_POWER_DEADBAND;
        motor.maxLoopSeconds = RobotConstants.MAX_LOOP_SECONDS;
        motor.getController().derivativeFilter = RobotConstants.FLYWHEEL_D_FILTER;

        if (targetRpm > 0) {
            motor.setMotionMagicVelocity(targetRpm, RobotConstants.FLYWHEEL_RAMP_RPM_PER_SECOND);
        } else {
            motor.neutral();
        }
        motor.update();
    }

    // Skips the control loop, for measuring the gains. Call once per loop instead of update().
    public void runAtVolts(double volts) {
        targetRpm = 0;
        motor.setVoltage(volts);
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
