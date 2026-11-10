package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RobotConstants;

// The servos don't report where they are, so the turret keeps an estimate: each loop it moves toward
// the commanded angle at TURRET_SLEW_DEGREES_PER_SECOND. Good enough to know when a big swing has
// finished, which is what the fire gate needs.
public class Turret {
    private final ServoImplEx turret1;
    private final ServoImplEx turret2;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double targetAngle = 0;
    private double estimatedAngle = 0;
    // What was last sent to the servos. NaN so the first command always goes through.
    private double writtenAngle = Double.NaN;

    public Turret(HardwareMap hardwareMap) {
        turret1 = hardwareMap.get(ServoImplEx.class, RobotConstants.TURRET1_NAME);
        turret2 = hardwareMap.get(ServoImplEx.class, RobotConstants.TURRET2_NAME);
        turret1.setDirection(RobotConstants.TURRET1_DIRECTION);
        turret2.setDirection(RobotConstants.TURRET2_DIRECTION);

        PwmControl.PwmRange pwmRange = new PwmControl.PwmRange(
                RobotConstants.TURRET_PWM_MIN_US, RobotConstants.TURRET_PWM_MAX_US);
        turret1.setPwmRange(pwmRange);
        turret2.setPwmRange(pwmRange);
    }

    public void setAngle(double degrees) {
        targetAngle = Range.clip(degrees, RobotConstants.TURRET_MIN_ANGLE, RobotConstants.TURRET_MAX_ANGLE);
        // Each write costs loop time, so skip changes too small to move the servos.
        if (Math.abs(targetAngle - writtenAngle) < RobotConstants.TURRET_WRITE_DEADBAND_DEGREES) {
            return;
        }
        if (Double.isNaN(writtenAngle)) {
            // The first command is when the servos start moving, so the estimate's clock starts here,
            // not back in init.
            loopTimer.reset();
        }
        writtenAngle = targetAngle;
        double position = RobotConstants.TURRET_CENTER_POSITION + targetAngle / RobotConstants.TURRET_SERVO_RANGE_DEGREES;
        turret1.setPosition(position);
        turret2.setPosition(position);
    }

    // Call once per loop.
    public void update() {
        // Capped so a slow loop can only make the estimate lag, which holds a shot, never fires early.
        double dt = Math.min(loopTimer.seconds(), RobotConstants.MAX_LOOP_SECONDS);
        double maxStep = RobotConstants.TURRET_SLEW_DEGREES_PER_SECOND * dt;
        loopTimer.reset();
        estimatedAngle += Range.clip(targetAngle - estimatedAngle, -maxStep, maxStep);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    public double getEstimatedAngle() {
        return estimatedAngle;
    }

    public double getServoPosition() {
        return turret1.getPosition();
    }

    public Command centerCommand() {
        return Commands.instant(() -> setAngle(0)).requiring(this);
    }
}
