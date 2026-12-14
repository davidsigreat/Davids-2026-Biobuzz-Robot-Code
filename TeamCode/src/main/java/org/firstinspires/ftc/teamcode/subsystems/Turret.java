package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RobotConstants;

// The servos don't report where they are, so the turret keeps an estimate: each loop it moves toward
// the commanded angle at TURRET_SLEW_DEGREES_PER_SECOND. Good enough to know when a big swing has
// finished, which is what the fire gate needs.
public class Turret {
    private final ServoImplEx turret1;
    private final ServoImplEx turret2;
    private static final double NANOS_TO_SECONDS = 1e-9;
    private long lastUpdateNanos = System.nanoTime();
    // 1 / TURRET_SERVO_RANGE_DEGREES, worked out again only when the range is edited.
    private double cachedRange = Double.NaN;
    private double positionPerDegree = 0;
    private double targetAngle = 0;
    private double estimatedAngle = 0;
    // What was last sent to the servos. NaN so the first command always goes through.
    private double writtenAngle = Double.NaN;
    private long lastWriteNanos = 0;
    // When the current seam hold began, or -1 when not holding.
    private long seamHoldStartNanos = -1;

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
        write(System.nanoTime());
    }

    // Sends targetAngle to the servos, unless it's too small a change to move them, or the last write
    // was less than TURRET_MIN_WRITE_INTERVAL_SECONDS ago: the hub only sends a servo pulse every
    // 20 ms, so faster writes are replaced before they go out. A held-back write goes out from
    // update(), so the last command always reaches the servos.
    private void write(long now) {
        // Each write costs loop time, so skip changes too small to move the servos.
        if (Math.abs(targetAngle - writtenAngle) < RobotConstants.TURRET_WRITE_DEADBAND_DEGREES) {
            return;
        }
        if (Double.isNaN(writtenAngle)) {
            // The first command is when the servos start moving, so the estimate's clock starts here,
            // not back in init.
            lastUpdateNanos = now;
        } else if ((now - lastWriteNanos) * NANOS_TO_SECONDS < RobotConstants.TURRET_MIN_WRITE_INTERVAL_SECONDS) {
            return;
        }
        lastWriteNanos = now;
        writtenAngle = targetAngle;
        if (RobotConstants.TURRET_SERVO_RANGE_DEGREES != cachedRange) {
            cachedRange = RobotConstants.TURRET_SERVO_RANGE_DEGREES;
            positionPerDegree = 1 / cachedRange;
        }
        double position = RobotConstants.TURRET_CENTER_POSITION + targetAngle * positionPerDegree;
        turret1.setPosition(position);
        turret2.setPosition(position);
    }

    // Points at an angle that can be anywhere around the circle, handling the blind zone between the
    // limits (behind TURRET_MIN_ANGLE and TURRET_MAX_ANGLE, at +-180) without swinging back and forth.
    // Use this for tracking; setAngle is for fixed positions.
    public void aimAt(double degrees) {
        double min = RobotConstants.TURRET_MIN_ANGLE;
        double max = RobotConstants.TURRET_MAX_ANGLE;
        double hysteresis = RobotConstants.TURRET_WRAP_HYSTERESIS_DEGREES;
        // A hold that lasts is a target that really is there, not noise, so it gives up and swings.
        boolean holdExpired = false;
        if (isSeamHold(degrees, targetAngle, min, max, hysteresis)) {
            long now = System.nanoTime();
            if (seamHoldStartNanos < 0) {
                seamHoldStartNanos = now;
            }
            holdExpired = (now - seamHoldStartNanos) * NANOS_TO_SECONDS > RobotConstants.TURRET_WRAP_HOLD_SECONDS;
        } else {
            seamHoldStartNanos = -1;
        }
        setAngle(chooseAngle(degrees, targetAngle, min, max, hysteresis, holdExpired));
    }

    // Where to point for a target angle, given where the turret is now. Plain math, so it can be tested
    // without a robot.
    //   In the blind zone: hold at whichever limit is nearer where the turret is now, so it stays put
    //   instead of jumping to the other end as the target crosses +-180.
    //   In reach: point at it, unless that's a seam hold (see isSeamHold) that hasn't expired. Then
    //   hold at the near limit: noise at the seam would otherwise swing it a full turn and back.
    public static double chooseAngle(double target, double current, double min, double max, double hysteresis,
                                     boolean holdExpired) {
        double desired = wrapDegrees(target);
        if (desired < min || desired > max) {
            return nearEnd(current, min, max);
        }
        if (!holdExpired && isSeamHold(desired, current, min, max, hysteresis)) {
            return nearEnd(current, min, max);
        }
        return desired;
    }

    // Whether a reachable target is only reachable the long way round (the short way crosses the blind
    // zone), and is still within hysteresis of the far limit, so it may just be noise at the seam.
    public static boolean isSeamHold(double target, double current, double min, double max, double hysteresis) {
        double desired = wrapDegrees(target);
        if (desired < min || desired > max) {
            return false;
        }
        boolean longWayRound = Math.abs(desired - current) > 180;
        double farEnd = desired < 0 ? min : max;
        return longWayRound && Math.abs(desired - farEnd) < hysteresis;
    }

    private static double nearEnd(double current, double min, double max) {
        return current >= (min + max) * 0.5 ? max : min;
    }

    private static final double INVERSE_360 = 1.0 / 360;

    // The same angle from -180 to 180.
    public static double wrapDegrees(double degrees) {
        return degrees - 360 * Math.floor((degrees + 180) * INVERSE_360);
    }

    // Call once per loop, after anything that sets the angle.
    public void update() {
        long now = System.nanoTime();
        write(now);
        if (Double.isNaN(writtenAngle)) {
            return;
        }
        // Capped so a slow loop can only make the estimate lag, which holds a shot, never fires early.
        double dt = Math.min((now - lastUpdateNanos) * NANOS_TO_SECONDS, RobotConstants.MAX_LOOP_SECONDS);
        lastUpdateNanos = now;
        double maxStep = RobotConstants.TURRET_SLEW_DEGREES_PER_SECOND * dt;
        // Toward what the servos were sent, since a held-back write hasn't moved them yet.
        estimatedAngle += Range.clip(writtenAngle - estimatedAngle, -maxStep, maxStep);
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
