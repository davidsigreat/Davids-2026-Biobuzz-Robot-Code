package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RobotConstants;

public class Flywheel {
    // Only this motor has an encoder, so it is the only speed reading.
    private final DcMotorEx leftMotor;
    private final DcMotorEx rightMotor;
    private final VoltageSensor battery;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime batteryTimer = new ElapsedTime();
    private double batteryVoltage;
    private double targetRpm = 0;
    private double setpointRpm = 0;
    private double currentRpm = 0;
    private double lastError = 0;
    private double errorRate = 0;
    private double power = 0;

    public Flywheel(HardwareMap hardwareMap) {
        leftMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.FLYWHEEL_LEFT_NAME);
        rightMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.FLYWHEEL_RIGHT_NAME);
        leftMotor.setDirection(RobotConstants.FLYWHEEL_LEFT_DIRECTION);
        rightMotor.setDirection(RobotConstants.FLYWHEEL_RIGHT_DIRECTION);
        setUp(leftMotor);
        setUp(rightMotor);

        battery = hardwareMap.voltageSensor.iterator().next();
        batteryVoltage = Math.max(battery.getVoltage(), RobotConstants.BATTERY_MIN_VOLTS);
    }

    // Each read costs loop time, so only every BATTERY_READ_SECONDS, smoothed. The floor stops one bad
    // reading from spiking the output.
    private void readBattery() {
        if (batteryTimer.seconds() < RobotConstants.BATTERY_READ_SECONDS) {
            return;
        }
        batteryTimer.reset();
        double volts = Math.max(battery.getVoltage(), RobotConstants.BATTERY_MIN_VOLTS);
        batteryVoltage += RobotConstants.BATTERY_FILTER * (volts - batteryVoltage);
    }

    private void setUp(DcMotorEx motor) {
        // update() runs the velocity loop, so the hub's own loop stays off. The encoder still reads.
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(RobotConstants.FLYWHEEL_ZERO_POWER);
    }

    public void setTargetRpm(double rpm) {
        targetRpm = rpm;
    }

    public void stop() {
        targetRpm = 0;
    }

    // Call once per loop.
    public void update() {
        // Capped, because the first loop's time includes all of init, which would skip the ramp.
        double dt = Math.min(loopTimer.seconds(), RobotConstants.MAX_LOOP_SECONDS);
        loopTimer.reset();
        readRpm();
        readBattery();

        if (targetRpm <= 0) {
            // Start the next spin-up from the wheel's real speed, with no leftover error.
            setpointRpm = currentRpm;
            lastError = 0;
            errorRate = 0;
            applyPower(0);
            return;
        }

        double maxChange = RobotConstants.FLYWHEEL_RAMP_RPM_PER_SECOND * dt;
        double setpointChange = Range.clip(targetRpm - setpointRpm, -maxChange, maxChange);
        setpointRpm += setpointChange;

        double error = setpointRpm - currentRpm;
        errorRate += RobotConstants.FLYWHEEL_D_FILTER * ((error - lastError) / dt - errorRate);
        lastError = error;

        double feedforward = RobotConstants.FLYWHEEL_KS
                + RobotConstants.FLYWHEEL_KV * setpointRpm
                + RobotConstants.FLYWHEEL_KA * setpointChange / dt;
        double feedback = RobotConstants.FLYWHEEL_KP * error + RobotConstants.FLYWHEEL_KD * errorRate;
        // Never below 0: the wheel coasts down rather than being driven backwards.
        applyVolts(Math.max(feedforward + feedback, 0));
    }

    // Skips the control loop, for measuring the gains. Call once per loop instead of update().
    public void runAtVolts(double volts) {
        targetRpm = 0;
        readRpm();
        readBattery();
        applyVolts(Math.max(volts, 0));
    }

    // Voltage mode, like Phoenix VoltageOut: power is a fraction of the battery, so dividing by the
    // battery voltage gives the motors the same volts however charged it is.
    private void applyVolts(double volts) {
        applyPower(Range.clip(volts / batteryVoltage, 0, 1));
    }

    private void readRpm() {
        currentRpm = leftMotor.getVelocity() * 60 / RobotConstants.FLYWHEEL_TICKS_PER_REV;
    }

    // Each write is a command to the Expansion Hub, so tiny changes are skipped. Stopping and full
    // power always go through, so the wheel is never left slightly on, or short of full in spin-up.
    private void applyPower(double newPower) {
        boolean small = Math.abs(newPower - power) < RobotConstants.FLYWHEEL_POWER_DEADBAND;
        boolean endpoint = newPower == 0 || newPower == 1;
        if (newPower == power || (small && !endpoint)) {
            return;
        }
        power = newPower;
        leftMotor.setPower(power);
        rightMotor.setPower(power);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getRpm() {
        return currentRpm;
    }

    public double getPower() {
        return power;
    }

    public double getBatteryVoltage() {
        return batteryVoltage;
    }

    public boolean atSpeed() {
        return targetRpm > 0 && Math.abs(currentRpm - targetRpm) <= RobotConstants.FLYWHEEL_RPM_TOLERANCE;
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
