package org.firstinspires.ftc.teamcode.control;

// Gains for PIDSVAController, in volts, like a Phoenix 6 slot config. Units depend on what's
// controlled: for a flywheel in RPM, kV is volts per RPM; for an arm in degrees, kP is volts per degree.
//   kP: volts per unit of error
//   kI: volts per unit of error, per second it lasts
//   kD: volts per unit of error, per unit of error change per second
//   kS: volts to overcome friction, applied in the direction of motion
//   kV: volts per unit of velocity, to hold a speed
//   kA: volts per unit of acceleration, to change speed
//
// Fields are public and not final, so storing one in RobotConstants makes every gain editable live
// from Panels: the controller reads them each time it calculates.
public class PIDSVAGains {
    public double kP;
    public double kI;
    public double kD;
    public double kS;
    public double kV;
    public double kA;

    public PIDSVAGains() {
    }

    public PIDSVAGains(double kP, double kI, double kD, double kS, double kV, double kA) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kS = kS;
        this.kV = kV;
        this.kA = kA;
    }
}
