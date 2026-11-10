package org.firstinspires.ftc.teamcode.control;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

// Battery voltage for voltage mode: turns volts from a PIDSVAController into motor power, like
// Phoenix VoltageOut. Power is a fraction of whatever the battery has, so volts / battery gives the
// motor the same volts on a full or a flat battery.
//
// Each sensor read costs loop time, so it reads at most every readIntervalSeconds and smooths the
// readings. The floor stops one bad reading from spiking every output. One per mechanism is fine;
// they each read on their own interval.
public class BatteryVoltage {
    private final VoltageSensor sensor;
    private final ElapsedTime readTimer = new ElapsedTime();

    public double readIntervalSeconds = 0.5;
    // Smoothing per read, 0 to 1. 1 is no smoothing.
    public double filter = 0.5;
    public double minVolts = 9;

    private double volts;

    public BatteryVoltage(HardwareMap hardwareMap) {
        sensor = hardwareMap.voltageSensor.iterator().next();
        volts = Math.max(sensor.getVoltage(), minVolts);
    }

    // The smoothed voltage, reading the sensor first if it's been long enough.
    public double get() {
        if (readTimer.seconds() >= readIntervalSeconds) {
            readTimer.reset();
            double reading = Math.max(sensor.getVoltage(), minVolts);
            volts += filter * (reading - volts);
        }
        return volts;
    }

    // Motor power for a voltage, from -1 to 1.
    public double toPower(double outputVolts) {
        return Math.max(-1, Math.min(1, outputVolts / get()));
    }
}
