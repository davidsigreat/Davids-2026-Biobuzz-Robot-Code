package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;

import java.util.function.DoubleUnaryOperator;

// Shooting on the move. A shot keeps the robot's velocity after it leaves the shooter, so aiming at the
// goal while driving misses in the direction of travel. This aims at a "virtual target": the goal moved
// back by how far the shooter travels while the shot is in the air. Aim at it and shoot for its
// distance, and the shot's own drift carries it into the real goal.
//
// Same units and conventions as FieldMath: inches, seconds, radians, field frame. Takes everything as
// arguments, so it can be tested without a robot.
public class ShotSolver {

    public static class Solution {
        // Where the shot leaves the robot, after predicting forward by the latency.
        public final Pose shooter;
        public final double virtualX;
        public final double virtualY;
        // Shooter to virtual target, in inches. Use this for the flywheel RPM.
        public final double distance;
        public final double timeOfFlight;
        // Turret angle (FieldMath.turretAngle convention, degrees) that faces the virtual target.
        public final double turretAngle;
        // How fast that angle is changing, degrees per second, in the same convention. Used to lead
        // the turret servos, which lag their commanded position.
        public final double turretRateDegrees;

        Solution(Pose shooter, double virtualX, double virtualY, double distance, double timeOfFlight,
                 double turretAngle, double turretRateDegrees) {
            this.shooter = shooter;
            this.virtualX = virtualX;
            this.virtualY = virtualY;
            this.distance = distance;
            this.timeOfFlight = timeOfFlight;
            this.turretAngle = turretAngle;
            this.turretRateDegrees = turretRateDegrees;
        }
    }

    // robot: the latest pose. vx, vy: field-frame velocity, inches per second. omega: heading rate,
    // radians per second, + counterclockwise. latency: seconds to predict the pose forward by.
    // turretForward: TURRET_FORWARD_OFFSET_INCHES. timeOfFlight: seconds in the air for a distance.
    public static Solution solve(Pose robot, double vx, double vy, double omega, double latency,
                                 double turretForward, double targetX, double targetY,
                                 DoubleUnaryOperator timeOfFlight, int iterations) {
        // 1. Where the robot will be when the command actually takes effect.
        Pose predicted = new Pose(robot.x() + vx * latency, robot.y() + vy * latency,
                robot.heading() + omega * latency);

        // 2. Where the shot leaves the robot.
        Pose shooter = FieldMath.turretPose(predicted, turretForward);

        // 3. The shooter's velocity: the robot's, plus the spin of the offset around the center.
        double offsetX = shooter.x() - predicted.x();
        double offsetY = shooter.y() - predicted.y();
        double shooterVx = vx - omega * offsetY;
        double shooterVy = vy + omega * offsetX;

        // 4. Virtual target. Time of flight depends on distance, which depends on the virtual target,
        // so repeat a few times; it settles quickly.
        double virtualX = targetX;
        double virtualY = targetY;
        double time = 0;
        for (int i = 0; i < iterations; i++) {
            time = timeOfFlight.applyAsDouble(Math.hypot(virtualX - shooter.x(), virtualY - shooter.y()));
            virtualX = targetX - shooterVx * time;
            virtualY = targetY - shooterVy * time;
        }

        double dx = virtualX - shooter.x();
        double dy = virtualY - shooter.y();
        double distance = Math.hypot(dx, dy);

        // 5. Turret angle, and how fast it's changing. The line to the target swings at aimRate
        // (field frame, + counterclockwise) as the shooter moves past it, and the chassis turning at
        // omega takes the turret with it. FieldMath's turret angle is + clockwise, hence the minus.
        double turretAngle = FieldMath.turretAngle(shooter, virtualX, virtualY);
        double aimRate = distance > 1e-6 ? (dy * shooterVx - dx * shooterVy) / (distance * distance) : 0;
        double turretRateDegrees = -Math.toDegrees(aimRate - omega);

        return new Solution(shooter, virtualX, virtualY, distance, time, turretAngle, turretRateDegrees);
    }
}
