package org.firstinspires.ftc.teamcode;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MatchLoader;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

import java.util.List;

// Everything TeleOp and Auto share: the subsystems, the Ivy update loop, and commands that use more
// than one subsystem. Don't call setStart/setEnd/requiring on an Ivy group: it replaces the group's logic.
//
// All poses are written for the blue side. The field is the same when rotated 180 degrees, so a robot
// set up the same way on red sees the same thing around it, and the same code works with no alliance
// setting. On red, Panels shows the robot on the blue side.
public class Robot {
    // Static so it carries over from Auto into TeleOp.
    private static Pose lastPose = new Pose(FieldMath.FIELD_SIZE / 2, FieldMath.FIELD_SIZE / 2, 0);

    private boolean feeding = false;

    private final List<LynxModule> hubs;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double loopMs = 0;
    // Field-frame robot velocity (inches/s) and heading rate (rad/s), low-pass filtered.
    private double filteredVx = 0;
    private double filteredVy = 0;
    private double filteredOmega = 0;

    public final Follower follower;
    public final Intake intake;
    public final Flywheel flywheel;
    public final Turret turret;
    public final Stopper stopper;
    public final MatchLoader matchLoader;

    public Robot(HardwareMap hardwareMap) {
        // The scheduler is static, so commands from the last OpMode would otherwise still be in it.
        Scheduler.reset();

        // Reads every motor encoder on a hub in one transaction per loop, instead of one per call.
        // MANUAL means the cache is only refreshed when update() clears it.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        follower = Constants.create(hardwareMap);
        // Creating the follower resets the Pinpoint, so restore where the last OpMode ended.
        follower.setPose(lastPose);
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        stopper = new Stopper(hardwareMap);
        matchLoader = new MatchLoader(hardwareMap);
    }

    // Call from start(), not init(), so nothing moves before the match starts.
    public void home() {
        stopper.close();
        matchLoader.retract();
        turret.setAngle(0);
    }

    // Call once per loop.
    public void update() {
        loopMs = loopTimer.milliseconds();
        loopTimer.reset();
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        // Commands aim from the pose of the last follower.update(). SHOT_LATENCY_SECONDS covers that.
        Scheduler.execute();
        flywheel.update();
        follower.update();
        lastPose = follower.pose();
        updateVelocity();
        showPoseOnPanels();
    }

    private void updateVelocity() {
        Velocity velocity = follower.velocity();
        double vx = velocity.vx;
        double vy = velocity.vy;
        if (RobotConstants.VELOCITY_IN_ROBOT_FRAME) {
            double heading = follower.pose().heading();
            double cos = Math.cos(heading);
            double sin = Math.sin(heading);
            vx = velocity.vx * cos - velocity.vy * sin;
            vy = velocity.vx * sin + velocity.vy * cos;
        }
        double smoothing = RobotConstants.VELOCITY_FILTER;
        filteredVx += smoothing * (vx - filteredVx);
        filteredVy += smoothing * (vy - filteredVy);
        filteredOmega += smoothing * (velocity.omega - filteredOmega);
    }

    public double getLoopMs() {
        return loopMs;
    }

    public double getVx() {
        return filteredVx;
    }

    public double getVy() {
        return filteredVy;
    }

    public double getOmega() {
        return filteredOmega;
    }

    private Pose[] goals() {
        return new Pose[] {
                new Pose(RobotConstants.BLUE_GOAL_1_X, RobotConstants.BLUE_GOAL_1_Y, 0),
                new Pose(RobotConstants.BLUE_GOAL_2_X, RobotConstants.BLUE_GOAL_2_Y, 0)
        };
    }

    private int goalIndex() {
        return follower.pose().y() > RobotConstants.GOAL_SPLIT_Y ? 0 : 1;
    }

    private Pose goal() {
        return goals()[goalIndex()];
    }

    // 1 or 2, matching the names in RobotConstants.
    public int goalNumber() {
        return goalIndex() + 1;
    }

    private Pose turretPose() {
        return FieldMath.turretPose(follower.pose(), RobotConstants.TURRET_FORWARD_OFFSET_INCHES);
    }

    // From the turret, since that's where shots leave the robot. The real goal, not the virtual target,
    // so it's right for the minimum distance check and for tuning the RPM curve standing still.
    public double distanceToGoal() {
        return FieldMath.distance(turretPose(), goal());
    }

    // Seconds a shot spends in the air at a distance. A straight line until it's measured.
    public static double timeOfFlight(double distance) {
        return RobotConstants.TOF_BASE_SECONDS + RobotConstants.TOF_SECONDS_PER_INCH * distance;
    }

    // The shot for the current goal, aimed at the virtual target that makes up for the robot's motion.
    // With SHOOT_ON_MOVE off it's solved with the robot standing still, which aims at the goal itself.
    public ShotSolver.Solution shot() {
        Pose goal = goal();
        boolean onMove = RobotConstants.SHOOT_ON_MOVE;
        return ShotSolver.solve(follower.pose(),
                onMove ? filteredVx : 0,
                onMove ? filteredVy : 0,
                onMove ? filteredOmega : 0,
                onMove ? RobotConstants.SHOT_LATENCY_SECONDS : 0,
                RobotConstants.TURRET_FORWARD_OFFSET_INCHES,
                goal.x(), goal.y(), Robot::timeOfFlight, RobotConstants.SHOT_SOLVER_ITERATIONS);
    }

    // Flywheel RPM for a distance from the goal.
    public static double rpmForDistance(double distance) {
        return RobotConstants.SHOT_RPM_BASE * Math.pow(RobotConstants.SHOT_RPM_GROWTH, distance)
                * RobotConstants.SHOT_RPM_MULTIPLIER;
    }

    // Flywheel RPM for the distance to the virtual target.
    public double shotRpm() {
        return rpmForDistance(shot().distance);
    }

    public boolean farEnoughToShoot() {
        return distanceToGoal() > RobotConstants.MIN_SHOT_DISTANCE_INCHES;
    }

    // Turret angle that faces the virtual target, which can be past what the turret can reach.
    public double angleToGoal() {
        return shot().turretAngle;
    }

    public boolean goalInTurretRange() {
        double angle = angleToGoal();
        return angle >= RobotConstants.TURRET_MIN_ANGLE && angle <= RobotConstants.TURRET_MAX_ANGLE;
    }

    // Call with the robot pushed square into any field corner.
    public void resetPoseToCorner() {
        follower.setPose(FieldMath.cornerPose(follower.pose(), RobotConstants.ROBOT_CENTER_TO_FRONT_INCHES,
                RobotConstants.ROBOT_CENTER_TO_BACK_INCHES, RobotConstants.ROBOT_WIDTH_INCHES));
    }

    // Keeps the turret on the closest goal. With useShotRpm, it also keeps the flywheel at the right
    // RPM for that distance while it's on. Doesn't require the flywheel, so turning it on and off doesn't
    // stop the aiming.
    public Command aimCommand(boolean useShotRpm) {
        return Commands.infinite(() -> {
            ShotSolver.Solution shot = shot();
            // While the aim is swinging, lead it by how far it swings while the servos catch up.
            double lead = RobotConstants.SHOOT_ON_MOVE
                    ? shot.turretRateDegrees * RobotConstants.TURRET_SERVO_LAG_SECONDS : 0;
            turret.setAngle(shot.turretAngle + lead);
            if (useShotRpm && flywheel.getTargetRpm() > 0) {
                flywheel.setTargetRpm(rpmForDistance(shot.distance));
            }
        }).requiring(turret);
    }

    // Draws the robot at its real size on the Panels field, from the odometry pose. Panels rectangles
    // can't rotate, so this draws the four sides as lines. The front side is white.
    private void showPoseOnPanels() {
        Pose pose = follower.pose();
        double x = pose.x();
        double y = pose.y();
        double heading = pose.heading();
        double[][] corners = FieldMath.robotCorners(pose, RobotConstants.ROBOT_CENTER_TO_FRONT_INCHES,
                RobotConstants.ROBOT_CENTER_TO_BACK_INCHES, RobotConstants.ROBOT_WIDTH_INCHES);

        FieldManager field = PanelsField.INSTANCE.getField();
        field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
        for (int i = 0; i < corners.length; i++) {
            String color = i == 0 ? PanelsField.INSTANCE.getWHITE() : PanelsField.INSTANCE.getBLUE();
            double[] next = corners[(i + 1) % corners.length];
            field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), color, 1);
            field.moveCursor(corners[i][0], corners[i][1]);
            field.line(next[0], next[1]);
        }

        // The goal being tracked is red, and the other one is black.
        Pose[] goals = goals();
        for (int i = 0; i < goals.length; i++) {
            String color = i == goalIndex() ? PanelsField.INSTANCE.getRED() : PanelsField.INSTANCE.getBLACK();
            field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), color, 1);
            field.moveCursor(goals[i].x(), goals[i].y());
            field.circle(3);
        }
        // The virtual target being aimed at, which sits on the goal when standing still.
        ShotSolver.Solution shot = shot();
        field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), PanelsField.INSTANCE.getWHITE(), 1);
        field.moveCursor(shot.virtualX, shot.virtualY);
        field.circle(1.5);
        field.update();

        TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.addData("Robot X", x);
        panelsTelemetry.addData("Robot Y", y);
        panelsTelemetry.addData("Robot Heading", Math.toDegrees(heading));
        panelsTelemetry.update();
    }

    // Waits for the flywheel to reach speed once, then keeps the stopper open and the intake running
    // until cancelled, even if the speed drops between shots. Pauses while too close to the goal, then
    // waits for speed again.
    public Command feedCommand() {
        return Command.build()
                .setStart(() -> feeding = false)
                .setExecute(this::runFeed)
                .setEnd(end -> stopFeed())
                .requiring(stopper, intake);
    }

    private void runFeed() {
        if (!farEnoughToShoot()) {
            feeding = false;
        } else if (flywheel.atSpeed()) {
            feeding = true;
        }

        if (feeding) {
            stopper.open();
            intake.shoot();
        } else {
            stopFeed();
        }
    }

    private void stopFeed() {
        stopper.close();
        intake.stop();
    }

    // Fires one game piece each time the flywheel is at speed and the robot is far enough from the goal.
    // The flywheel must already be spinning and the robot past the minimum distance, or this waits
    // forever. Runs the intake to push game pieces up to the stopper.
    public Command shootCommand(int shots) {
        return shootCommand(shots, RobotConstants.SHOOT_FEED_MS);
    }

    // Same, with the stopper open for feedMs per shot.
    public Command shootCommand(int shots, double feedMs) {
        Command oneShot = Groups.sequential(
                Commands.waitUntil(() -> flywheel.atSpeed() && farEnoughToShoot()),
                Groups.deadline(Commands.waitMs(feedMs), stopper.openCommand())
        );
        return Groups.deadline(Groups.repeat(oneShot, shots), intake.shootCommand());
    }
}
