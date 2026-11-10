package org.firstinspires.ftc.teamcode;

// Shooting on the move. A shot keeps the robot's velocity after it leaves the shooter, so aiming at the
// goal while driving misses in the direction of travel. This aims at a "virtual target": the goal moved
// back by how far the shooter travels while the shot is in the air. Aim at it and shoot for its
// distance, and the shot's own drift carries it into the real goal.
//
// Same units and conventions as FieldMath: inches, seconds, radians, field frame. Plain doubles in and
// one reused Solution out, so it makes no garbage each loop. Plain Java, so it can be tested without a
// robot.
public class ShotSolver {

    private static final double RADIANS_TO_DEGREES = 180 / Math.PI;
    private static final double INVERSE_360 = 1.0 / 360;

    // Filled in by solve(). One per robot, reused every loop, so read it before the next solve.
    public static class Solution {
        // Where the shot leaves the robot, after predicting forward by the latency.
        public double shooterX;
        public double shooterY;
        public double virtualX;
        public double virtualY;
        // Shooter to virtual target, in inches. Use this for the flywheel RPM.
        public double distance;
        public double timeOfFlight;
        // Turret angle (FieldMath.turretAngle convention, degrees) that faces the virtual target.
        public double turretAngle;
        // How fast that angle is changing, degrees per second, in the same convention. Used to lead
        // the turret servos, which lag their commanded position.
        public double turretRateDegrees;
    }

    private ShotSolver() {
    }

    // robotX, robotY, heading: the latest pose. vx, vy: field-frame velocity, inches per second.
    // omega: heading rate, radians per second, + counterclockwise. latency: seconds to predict the pose
    // forward by. turretForward: TURRET_FORWARD_OFFSET_INCHES. Time of flight is the straight line
    // tofBase + tofPerInch * distance.
    public static void solve(double robotX, double robotY, double heading, double vx, double vy, double omega,
                             double latency, double turretForward, double targetX, double targetY,
                             double tofBase, double tofPerInch, int iterations, Solution out) {
        // 1. Where the robot will be when the command actually takes effect.
        double predictedX = robotX + vx * latency;
        double predictedY = robotY + vy * latency;
        double predictedHeading = heading + omega * latency;

        // 2. Where the shot leaves the robot: the turret pivot, turretForward ahead of the center.
        double offsetX = turretForward * Math.cos(predictedHeading);
        double offsetY = turretForward * Math.sin(predictedHeading);
        double shooterX = predictedX + offsetX;
        double shooterY = predictedY + offsetY;

        // 3. The shooter's velocity: the robot's, plus the spin of the offset around the center.
        double shooterVx = vx - omega * offsetY;
        double shooterVy = vy + omega * offsetX;

        // 4. Virtual target. Time of flight depends on distance, which depends on the virtual target,
        // so repeat a few times; it settles quickly.
        double virtualX = targetX;
        double virtualY = targetY;
        double time = 0;
        for (int i = 0; i < iterations; i++) {
            double dx = virtualX - shooterX;
            double dy = virtualY - shooterY;
            time = tofBase + tofPerInch * Math.sqrt(dx * dx + dy * dy);
            virtualX = targetX - shooterVx * time;
            virtualY = targetY - shooterVy * time;
        }

        double dx = virtualX - shooterX;
        double dy = virtualY - shooterY;
        double distanceSquared = dx * dx + dy * dy;

        // 5. Turret angle (FieldMath.turretAngle, inlined), and how fast it's changing. The line to the
        // target swings at aimRate (field frame, + counterclockwise) as the shooter moves past it, and
        // the chassis turning at omega takes the turret with it. The turret angle is + clockwise, hence
        // the minus.
        double degrees = 180 - (Math.atan2(dy, dx) - predictedHeading) * RADIANS_TO_DEGREES;
        double aimRate = distanceSquared > 1e-12 ? (dy * shooterVx - dx * shooterVy) / distanceSquared : 0;

        out.shooterX = shooterX;
        out.shooterY = shooterY;
        out.virtualX = virtualX;
        out.virtualY = virtualY;
        out.distance = Math.sqrt(distanceSquared);
        out.timeOfFlight = time;
        out.turretAngle = degrees - 360 * Math.floor((degrees + 180) * INVERSE_360);
        out.turretRateDegrees = -(aimRate - omega) * RADIANS_TO_DEGREES;
    }
}
