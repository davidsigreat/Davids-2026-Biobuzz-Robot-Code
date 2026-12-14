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

// Like 2.5 Tip Solo, with an extra run along the left wall. Drives path 1 off the wall and fires the
// preloads there. Then intakes along path 2 (into the corner, slower on its second half) and the first
// half of path 3 up the field, where the intake stops and the match loader goes down. At the end of
// path 3 it fires again, then intakes along path 4 to the hive and paths 5 and 6 (back and forth
// against it), waits PATH6_WAIT_MS there still intaking, then intakes along path 7 back to the
// shooting spot and fires as soon as it ends, raising the match loader as it starts. Then drives path
// 8 to the left wall, intakes along path 9 up the wall and the first half of path 10 back to the far
// shooting spot, and fires at the end of path 10. Then lowers the match loader, intakes along path 11
// to the wall and paths 12 and 13 (back and forth against it, at reduced speed), waits PATH13_WAIT_MS
// at the end of path 13 still intaking, and intakes along the first half of path 14, where the intake
// stops. At the end of path 14 it fires the last volley, raises the match loader, and drives path 15.
// The turret and flywheel track the goal from the robot's pose the whole time.
@Autonomous(name = "3 Tip Solo", preselectTeleOp = "Drive")
public class ThreeTipSoloAuto extends OpMode {

    // How far along path 3 the intake stops and the match loader goes down, as a fraction of its length.
    private static final double PATH3_LOADER_DOWN = 0.5;
    // How long the robot waits at the end of path 6, still intaking, before path 7.
    private static final double PATH6_WAIT_MS = 875;
    // How far along path 10 the intake stops, as a fraction of its length.
    private static final double PATH10_INTAKE_STOP = 0.5;
    // How long the robot waits at the end of path 13, still intaking, before path 14.
    private static final double PATH13_WAIT_MS = 400;
    // How far along path 14 the intake stops, as a fraction of its length.
    private static final double PATH14_INTAKE_STOP = 0.5;
    // Most time paths 4 to 6, and paths 12 and 13, may take in all before the auto moves on anyway.
    // Stuck detection relies on the odometry, which can still read motion while the robot pushes
    // against the hive or the wall, so this is the backstop. The hive one also covers the drive
    // over on path 4.
    private static final double HIVE_TIMEOUT_MS = 2000;
    private static final double WALL_TIMEOUT_MS = 500;
    // Most time path 9, up along the left wall, may take before the auto moves on to path 10 anyway.
    private static final double PATH9_TIMEOUT_MS = 2500;
    // The follower reports a new path as complete until its first update, so wait that out.
    private static final double PATH_START_WAIT_MS = 100;
    // On paths 4 to 6, 9, 11 to 13 and 15, the robot moves on once it has been slower than STUCK_SPEED (inches per second) for
    // STUCK_MS, even if the path isn't done, such as when it's pushed up against something.
    private static final double STUCK_SPEED = 2;
    private static final double STUCK_MS = 500;

    // Last time the robot was moving faster than STUCK_SPEED, in OpMode seconds.
    private double lastMovingTime = 0;

    private final ThreeTipSoloPaths paths = new ThreeTipSoloPaths();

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
                // Shooting waits for speed and aim before each ball.
                robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.THREE_TIP_SOLO_FEED_MS),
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
                robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.THREE_TIP_SOLO_MID_FEED_MS),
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
                // The match loader goes up as this volley starts, and stays up for paths 8 to 10.
                Commands.instant(robot.matchLoader::retract),
                robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.THREE_TIP_SOLO_MID_FEED_MS),
                // Goes straight into path 9 without waiting to settle, so the intake starts as soon as
                // path 8 ends.
                PedroCommands.follow(robot.follower, paths.path8()).requiring(robot.follower),
                // Path 9 runs up along the wall, so it moves on if the robot stops short.
                Groups.deadline(
                        Groups.sequential(
                                // Moves on after PATH9_TIMEOUT_MS even if path 9 isn't done.
                                Groups.race(
                                        driveUntilStuck(paths.path9()),
                                        Commands.waitMs(PATH9_TIMEOUT_MS)
                                ),
                                startPathUntil(paths.path10(), PATH10_INTAKE_STOP)
                        ),
                        robot.intake.inCommand()
                ),
                Commands.waitUntil(() -> !robot.follower.isBusy()),
                shoot(),
                // The match loader goes back down for paths 11 to 14.
                Commands.instant(robot.matchLoader::load),
                // Path 11 ends at the wall and paths 12 and 13 go back and forth against it, so each moves
                // on once the robot stops.
                Groups.deadline(
                        Groups.sequential(
                                driveUntilStuck(paths.path11()),
                                // Moves on after WALL_TIMEOUT_MS even if paths 12 and 13 aren't done.
                                Groups.race(
                                        Groups.sequential(
                                                driveUntilStuck(paths.path12()),
                                                driveUntilStuck(paths.path13())
                                        ),
                                        Commands.waitMs(WALL_TIMEOUT_MS)
                                ),
                                // Waits at the wall, still intaking.
                                Commands.waitMs(PATH13_WAIT_MS),
                                startPathUntil(paths.path14(), PATH14_INTAKE_STOP)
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
                // Path 15 ends near the wall, so it moves on once the robot stops.
                driveUntilStuck(paths.path15())
        ).schedule();
    }

    // Fires AUTO_SHOT_COUNT balls, one each time the flywheel is at speed and the aim is ready.
    private Command shoot() {
        return robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.THREE_TIP_SOLO_FEED_MS);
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
