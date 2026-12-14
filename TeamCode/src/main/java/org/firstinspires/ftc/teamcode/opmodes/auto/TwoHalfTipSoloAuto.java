package org.firstinspires.ftc.teamcode.opmodes.auto;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.ivy.pedro.PedroCommands;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;

// Like 2 Tip Solo, but shoots away from the hive and the wall. Drives path 1 off the wall and fires the
// preloads there. Then intakes along path 2 (into the corner, slower on its second half) and the first
// half of path 3 up the field, where the intake stops and the match loader goes down. At the end of
// path 3 it fires again, then intakes along path 4 to the hive, paths 5 and 6 (back and forth against
// it), waits PATH6_WAIT_MS there still intaking, then intakes along path 7 back to the shooting spot
// and fires a third time as soon as it ends. Then drives path 8, and
// intakes along paths 9 to 11 (back and forth against the wall, at reduced speed), waits
// PATH11_WAIT_MS at the end of path 11 still intaking, and intakes along the first half of path 12,
// where the intake stops. At the end of path 12 it fires a fourth time, raises the match loader, and
// drives path 13. The match loader is down from halfway along path 3 until then. The turret and
// flywheel track the goal from the robot's pose the whole time.
@Autonomous(name = "2.5 Tip Solo", preselectTeleOp = "Drive")
public class TwoHalfTipSoloAuto extends OpMode {

    // How far along path 3 the intake stops and the match loader goes down, as a fraction of its length.
    private static final double PATH3_LOADER_DOWN = 0.5;
    // How long the robot waits at the end of path 6, still intaking, before path 7.
    private static final double PATH6_WAIT_MS = 1500;
    // How long the robot waits at the end of path 11, still intaking, before path 12.
    private static final double PATH11_WAIT_MS = 1000;
    // How far along path 12 the intake stops, as a fraction of its length.
    private static final double PATH12_INTAKE_STOP = 0.5;
    // Most time paths 4 to 6, and paths 9 to 11, may take in all before the auto moves on anyway.
    // Stuck detection relies on the odometry, which can still read motion while the robot pushes
    // against the hive or the wall, so this is the backstop. The hive one also covers the drive
    // over on path 4, so it's longer.
    private static final double HIVE_TIMEOUT_MS = 3000;
    private static final double WALL_TIMEOUT_MS = 2000;
    // The follower reports a new path as complete until its first update, so wait that out.
    private static final double PATH_START_WAIT_MS = 100;
    // On paths 4 to 6, 9 to 11 and 13, the robot moves on once it has been slower than STUCK_SPEED (inches per second) for
    // STUCK_MS, even if the path isn't done, such as when it's pushed up against something.
    private static final double STUCK_SPEED = 2;
    private static final double STUCK_MS = 500;

    // Last time the robot was moving faster than STUCK_SPEED, in OpMode seconds.
    private double lastMovingTime = 0;

    private final TwoHalfTipSoloPaths paths = new TwoHalfTipSoloPaths();

    private Robot robot;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        // Aim straight at the goal. The robot shoots standing still in this auto.
        robot.allowShootOnMove = false;
        // Setting the pose moves nothing, so it's safe before the match.
        robot.follower.setPose(paths.start());
        // The turret is on servos, so it can turn to face the goal before the match.
        robot.turret.aimAt(robot.angleToGoal());
        // The stopper and match loader are servos too, so they settle into their starting positions now
        // instead of moving at the start of the match.
        robot.stopper.close();
        robot.matchLoader.retract();
    }

    @Override
    public void start() {
        // Like robot.home(), but leaves the turret where init aimed it.
        robot.stopper.close();
        robot.matchLoader.retract();
        robot.aimCommand(true).schedule();

        Groups.sequential(
                // Spins up while driving path 1, so it's likely at speed on arrival.
                robot.flywheel.spinUpCommand(robot.shotRpm()),
                drive(paths.path1()),
                // Shooting waits for speed and aim before each ball. The preloads feed faster.
                robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.TWO_HALF_TIP_FIRST_FEED_MS),
                Groups.deadline(
                        Groups.sequential(
                                // Goes straight into the second half without stopping at the middle.
                                PedroCommands.follow(robot.follower, paths.path2FirstHalf()).requiring(robot.follower),
                                drive(paths.path2SecondHalf()),
                                startPathUntil(paths.path3(), PATH3_LOADER_DOWN)
                        ),
                        robot.intake.inCommand()
                ),
                Commands.instant(robot.matchLoader::load),
                Commands.waitUntil(() -> !robot.follower.isBusy()),
                robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.TWO_HALF_TIP_SECOND_FEED_MS),
                // Shooting stops the intake when done, so turn it back on.
                Commands.instant(robot.intake::in),
                // Moves on after HIVE_TIMEOUT_MS even if paths 4 to 6 aren't done.
                Groups.race(
                        Groups.sequential(
                                driveUntilStuck(paths.path4()),
                                driveUntilStuck(paths.path5()),
                                driveUntilStuck(paths.path6())
                        ),
                        Commands.waitMs(HIVE_TIMEOUT_MS)
                ),
                // Waits at the hive, still intaking.
                Commands.waitMs(PATH6_WAIT_MS),
                // Still intaking on the way back to the shooting spot. Shoots as soon as the follower
                // finishes path 7, without waiting to settle; shooting waits for speed and aim anyway.
                PedroCommands.follow(robot.follower, paths.path7()).requiring(robot.follower),
                shoot(),
                drive(paths.path8()),
                // The match loader is still down. Paths 9 to 11 go back and forth against the wall, so
                // each moves on once the robot stops.
                Groups.deadline(
                        Groups.sequential(
                                // Moves on after WALL_TIMEOUT_MS even if paths 9 to 11 aren't done.
                                Groups.race(
                                        Groups.sequential(
                                                driveUntilStuck(paths.path9()),
                                                driveUntilStuck(paths.path10()),
                                                driveUntilStuck(paths.path11())
                                        ),
                                        Commands.waitMs(WALL_TIMEOUT_MS)
                                ),
                                // Waits at the wall, still intaking.
                                Commands.waitMs(PATH11_WAIT_MS),
                                startPathUntil(paths.path12(), PATH12_INTAKE_STOP)
                        ),
                        robot.intake.inCommand()
                ),
                Commands.waitUntil(() -> !robot.follower.isBusy()),
                shoot(),
                // Shooting already stops the intake; stopping it again makes sure it stays off.
                Commands.instant(() -> {
                    robot.matchLoader.retract();
                    robot.intake.stop();
                }),
                // Path 13 ends at the wall, so it moves on once the robot stops.
                driveUntilStuck(paths.path13())
        ).schedule();
    }

    // Fires AUTO_SHOT_COUNT balls, one each time the flywheel is at speed and the aim is ready. For the
    // third and fourth volleys.
    private Command shoot() {
        return robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.TWO_HALF_TIP_FEED_MS);
    }

    // Follows the path and finishes when the robot settles on its end pose, or once it has been
    // nearly still for STUCK_MS.
    private Command driveUntilStuck(Path path) {
        return Groups.sequential(
                Commands.instant(() -> {
                    robot.follower.follow(path);
                    lastMovingTime = getRuntime();
                }).requiring(robot.follower),
                Commands.waitMs(PATH_START_WAIT_MS),
                Commands.waitUntil(() -> !robot.follower.isBusy()
                        || (getRuntime() - lastMovingTime) * 1000 > STUCK_MS)
        );
    }

    // Starts the path and finishes once the robot is fraction of the way along it. The robot keeps
    // following the path after this.
    private Command startPathUntil(Path path, double fraction) {
        return Groups.sequential(
                Commands.instant(() -> robot.follower.follow(path)).requiring(robot.follower),
                Commands.waitMs(PATH_START_WAIT_MS),
                Commands.waitUntil(() -> robot.follower.completion() >= fraction)
        );
    }

    // Follows the path, then waits for the robot to settle on its end pose. The follow command alone
    // finishes 97.5% of the way along the path, while the robot is still moving.
    private Command drive(Path path) {
        return Groups.sequential(
                PedroCommands.follow(robot.follower, path).requiring(robot.follower),
                Commands.waitUntil(() -> !robot.follower.isBusy())
        );
    }

    @Override
    public void loop() {
        robot.update();
        if (Math.hypot(robot.getVx(), robot.getVy()) > STUCK_SPEED) {
            lastMovingTime = getRuntime();
        }

        Pose robotPose = robot.follower.pose();
        telemetry.addData("Robot X", robotPose.x());
        telemetry.addData("Robot Y", robotPose.y());
        telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Flywheel RPM", robot.flywheel.getRpm());
        telemetry.addData("Flywheel Target RPM", robot.flywheel.getTargetRpm());
        telemetry.addData("Turret Target", robot.turret.getTargetAngle());
        telemetry.addData("Goal In Turret Range", robot.goalInTurretRange());
        telemetry.addData("Loop ms", robot.getLoopMs());
        telemetry.addData("Battery V", robot.flywheel.getBatteryVoltage());
    }
}
