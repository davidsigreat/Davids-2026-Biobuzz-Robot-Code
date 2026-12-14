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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MatchLoader;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

// Everything TeleOp and Auto share: the subsystems, the Ivy update loop, and commands that use more
// than one subsystem. Don't call setStart/setEnd/requiring on an Ivy group: it replaces the group's logic.
//
// All poses are written for the red side. The field is the same when rotated 180 degrees, so a robot
// set up the same way on blue sees the same thing around it, and the same code works with no alliance
// setting. On blue, Panels shows the robot on the red side.
public class Robot {
    // Static so it carries over from Auto into TeleOp.
    private static Pose lastPose = new Pose(FieldMath.FIELD_SIZE * 0.5, FieldMath.FIELD_SIZE * 0.5, 0);
    private static final double RADIANS_TO_DEGREES = 180 / Math.PI;
    private static final double NANOS_TO_MS = 1e-6;

    private boolean feeding = false;
    // Set false to aim as if standing still in this OpMode only, whatever SHOOT_ON_MOVE says. Auto
    // turns it off; a new Robot (the next OpMode) starts with it on again.
    public boolean allowShootOnMove = true;
    // When set, the turret and flywheel aim as if the robot were already standing here, such as the
    // end of the path it's driving to a shooting spot. Null aims from where the robot really is.
    private Pose aimFrom = null;

    // An array, so the loop over it each update makes no iterator.
    private final LynxModule[] hubs;
    private long lastUpdateNanos = System.nanoTime();
    private long lastPanelsNanos = 0;
    private double loopMs = 0;
    // Where the last update() spent its time, in ms, for finding what's slow.
    private double schedulerMs = 0;
    private double mechanismsMs = 0;
    private double followerMs = 0;
    private double panelsMs = 0;
    // Solved at most once per loop: the first caller after update() solves it, the rest reuse it. One
    // object reused every loop, so aiming makes no garbage.
    private final ShotSolver.Solution shot = new ShotSolver.Solution();
    private boolean shotValid = false;
    // Turret pivot to the real goal, worked out with the shot.
    private double goalDistance = 0;
    // Field-frame robot velocity (inches/s) and heading rate (rad/s), low-pass filtered.
    private double filteredVx = 0;
    private double filteredVy = 0;
    private double filteredOmega = 0;
    // Backup for when the turret or its aim isn't working: the turret holds at 0, and the driver aims
    // by turning the robot. Shooting then waits only for flywheel speed.
    private boolean turretLocked = false;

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
        hubs = hardwareMap.getAll(LynxModule.class).toArray(new LynxModule[0]);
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
        long start = System.nanoTime();
        loopMs = (start - lastUpdateNanos) * NANOS_TO_MS;
        lastUpdateNanos = start;
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }

        // The follower goes first, so commands aim the turret and flywheel from this loop's pose, not
        // last loop's. The drive powers it writes come from commands run last loop, one loop behind,
        // which a driver can't feel; a stale aim shows up as missed moving shots.
        long t0 = System.nanoTime();
        follower.update();
        lastPose = follower.pose();
        updateVelocity();
        // The pose moved, so the next shot() solves again.
        shotValid = false;
        long t1 = System.nanoTime();
        Scheduler.execute();
        long t2 = System.nanoTime();
        flywheel.update();
        turret.update();
        long t3 = System.nanoTime();
        if ((t3 - lastPanelsNanos) * NANOS_TO_MS >= RobotConstants.PANELS_INTERVAL_MS) {
            lastPanelsNanos = t3;
            showPoseOnPanels();
        }
        long t4 = System.nanoTime();

        followerMs = (t1 - t0) * NANOS_TO_MS;
        schedulerMs = (t2 - t1) * NANOS_TO_MS;
        mechanismsMs = (t3 - t2) * NANOS_TO_MS;
        panelsMs = (t4 - t3) * NANOS_TO_MS;
    }

    // Where the last update() spent its time, in ms, for telemetry.
    public double getSchedulerMs() {
        return schedulerMs;
    }

    public double getMechanismsMs() {
        return mechanismsMs;
    }

    public double getFollowerMs() {
        return followerMs;
    }

    public double getPanelsMs() {
        return panelsMs;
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

    private boolean trackingGoal1() {
        return trackingGoal1(follower.pose());
    }

    private static boolean trackingGoal1(Pose pose) {
        return pose.y() > RobotConstants.GOAL_SPLIT_Y;
    }

    // Aims the turret and flywheel from pose until clearAimFrom, as if the robot were already there.
    // Use it while driving to a shooting spot, so both are ready on arrival.
    public void aimFrom(Pose pose) {
        aimFrom = pose;
        shotValid = false;
    }

    public void clearAimFrom() {
        aimFrom = null;
        shotValid = false;
    }

    // 1 or 2, matching the names in RobotConstants.
    public int goalNumber() {
        return trackingGoal1() ? 1 : 2;
    }

    // From the turret, since that's where shots leave the robot. The real goal, not the virtual target,
    // so it's right for the minimum distance check and for tuning the RPM curve standing still.
    public double distanceToGoal() {
        shot();
        return goalDistance;
    }

    // The shot for the current goal, aimed at the virtual target that makes up for the robot's motion.
    // With SHOOT_ON_MOVE off it's solved with the robot standing still, which aims at the goal itself.
    // The same object every loop, so read it before the next update().
    public ShotSolver.Solution shot() {
        if (shotValid) {
            return shot;
        }
        Pose pose = aimFrom != null ? aimFrom : follower.pose();
        boolean goal1 = trackingGoal1(pose);
        double goalX = goal1 ? RobotConstants.RED_GOAL_1_X : RobotConstants.RED_GOAL_2_X;
        double goalY = goal1 ? RobotConstants.RED_GOAL_1_Y : RobotConstants.RED_GOAL_2_Y;
        // Aiming from a planned pose is aiming from standing still there.
        boolean onMove = aimFrom == null && shootOnMove();
        ShotSolver.solve(pose.x(), pose.y(), pose.heading(),
                onMove ? filteredVx : 0,
                onMove ? filteredVy : 0,
                onMove ? filteredOmega : 0,
                onMove ? RobotConstants.SHOT_LATENCY_SECONDS : 0,
                RobotConstants.TURRET_FORWARD_OFFSET_INCHES, goalX, goalY,
                RobotConstants.TOF_BASE_SECONDS, RobotConstants.TOF_SECONDS_PER_INCH,
                RobotConstants.SHOT_SOLVER_ITERATIONS, shot);

        // The real goal from the turret pivot now, not predicted ahead.
        double forward = RobotConstants.TURRET_FORWARD_OFFSET_INCHES;
        double dx = goalX - (pose.x() + forward * Math.cos(pose.heading()));
        double dy = goalY - (pose.y() + forward * Math.sin(pose.heading()));
        goalDistance = Math.sqrt(dx * dx + dy * dy);

        shotValid = true;
        return shot;
    }

    private boolean shootOnMove() {
        return RobotConstants.SHOOT_ON_MOVE && allowShootOnMove;
    }

    // Flywheel RPM for a distance from the goal: BASE * GROWTH ^ distance * MULTIPLIER - OFFSET.
    public static double rpmForDistance(double distance) {
        return RobotConstants.SHOT_RPM_BASE * RobotConstants.SHOT_RPM_MULTIPLIER
                * Math.pow(RobotConstants.SHOT_RPM_GROWTH, distance) - RobotConstants.SHOT_RPM_OFFSET;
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

    // The angle the turret should be at for the shot: facing the virtual target, plus a lead while the
    // aim is swinging, for the time the servos take to catch up. Not limited to the turret's reach.
    public double aimAngle() {
        ShotSolver.Solution shot = shot();
        double lead = shootOnMove()
                ? shot.turretRateDegrees * RobotConstants.TURRET_SERVO_LAG_SECONDS : 0;
        return shot.turretAngle + lead;
    }

    // Everything but flywheel speed: far enough away, and the turret is where the shot needs it. That
    // also covers the goal being out of the turret's reach, and auto aim being off. With FIRE_GATE off,
    // only the distance counts, as before. With the turret locked, always ready.
    public boolean aimReady() {
        if (turretLocked) {
            return true;
        }
        if (!farEnoughToShoot()) {
            return false;
        }
        // Wrapped, so the error is measured the short way round: +175 and -179 are 6 degrees apart.
        return !RobotConstants.FIRE_GATE
                || Math.abs(Turret.wrapDegrees(aimAngle() - turret.getEstimatedAngle()))
                        <= RobotConstants.TURRET_AIM_TOLERANCE_DEGREES;
    }

    public boolean isTurretLocked() {
        return turretLocked;
    }

    // Locked: the turret holds at 0 and shooting skips the distance and turret aim checks. Takes
    // effect on the next loop of aimCommand; with auto aim off, call turret.setAngle(0) as well.
    public void setTurretLocked(boolean locked) {
        turretLocked = locked;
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
            if (turretLocked) {
                turret.setAngle(0);
            } else {
                turret.aimAt(aimAngle());
            }
            if (useShotRpm && flywheel.getTargetRpm() > 0) {
                flywheel.setTargetRpm(rpmForDistance(shot().distance));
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
        boolean goal1 = trackingGoal1();
        drawGoal(field, RobotConstants.RED_GOAL_1_X, RobotConstants.RED_GOAL_1_Y, goal1);
        drawGoal(field, RobotConstants.RED_GOAL_2_X, RobotConstants.RED_GOAL_2_Y, !goal1);
        // The virtual target being aimed at, which sits on the goal when standing still.
        ShotSolver.Solution shot = shot();
        field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), PanelsField.INSTANCE.getWHITE(), 1);
        field.moveCursor(shot.virtualX, shot.virtualY);
        field.circle(1.5);
        field.update();

        TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.addData("Robot X", x);
        panelsTelemetry.addData("Robot Y", y);
        panelsTelemetry.addData("Robot Heading", heading * RADIANS_TO_DEGREES);
        panelsTelemetry.update();
    }

    private static void drawGoal(FieldManager field, double x, double y, boolean tracked) {
        String color = tracked ? PanelsField.INSTANCE.getRED() : PanelsField.INSTANCE.getBLACK();
        field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), color, 1);
        field.moveCursor(x, y);
        field.circle(3);
    }

    // Waits for the flywheel to reach speed once, then keeps the stopper open and the intake running
    // until cancelled, even if the speed drops between shots. Pauses while too close to the goal, then
    // waits for speed again. Also pauses while the aim isn't ready (see aimReady), without waiting for
    // speed again.
    public Command feedCommand() {
        return Command.build()
                .setStart(() -> feeding = false)
                .setExecute(this::runFeed)
                .setEnd(end -> stopFeed())
                .requiring(stopper, intake);
    }

    private void runFeed() {
        if (!farEnoughToShoot() && !turretLocked) {
            feeding = false;
        } else if (flywheel.atSpeed()) {
            feeding = true;
        }

        // Only the speed check latches. Aim is checked every loop, so feeding pauses while the turret
        // swings or the goal is out of its reach, and picks up again without waiting for speed.
        // While waiting, the intake turns slowly against the closed stopper so the next piece is ready.
        if (feeding && aimReady()) {
            stopper.open();
            intake.shoot();
        } else {
            stopper.close();
            intake.shootLead();
        }
    }

    private void stopFeed() {
        stopper.close();
        intake.stop();
    }

    // Fires one game piece each time the flywheel is at speed and the aim is ready (see aimReady).
    // The flywheel must already be spinning, the robot past the minimum distance, and the goal in the
    // turret's reach, or this waits forever. Runs the intake slowly first, with the stopper closed,
    // then at shooting speed to push game pieces up through the stopper.
    public Command shootCommand(int shots) {
        return shootCommand(shots, RobotConstants.SHOOT_FEED_MS);
    }

    // Same, with the stopper open for feedMs per shot.
    public Command shootCommand(int shots, double feedMs) {
        Command oneShot = Groups.sequential(
                Commands.waitUntil(() -> flywheel.atSpeed() && aimReady()),
                Groups.deadline(Commands.waitMs(feedMs), stopper.openCommand())
        );
        return Groups.sequential(
                intakeLeadCommand(),
                Groups.deadline(Groups.repeat(oneShot, shots), intake.shootCommand())
        );
    }

    // Runs the intake slowly for SHOOT_INTAKE_LEAD_MS, with the stopper still closed.
    public Command intakeLeadCommand() {
        return Groups.deadline(Commands.waitMs(RobotConstants.SHOOT_INTAKE_LEAD_MS), intake.shootLeadCommand());
    }
}