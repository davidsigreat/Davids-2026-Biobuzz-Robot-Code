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

// Spins up while driving path 1. At its end, waits PATH1_WAIT_MS for the hive to tip, then lowers the
// match loader and fires. Then intakes along paths 2 to 5 at reduced speed with the match loader still
// down, and fires again as soon as path 5 ends. Then raises the match loader, stops the intake, drives
// path 6 to park, and stops the flywheel. The turret and flywheel track the goal from the robot's pose
// the whole time.
@Autonomous(name = "Assets Complimentary", preselectTeleOp = "Drive")
public class AssetsComplimentaryAuto extends OpMode {

    // How long the robot waits at the end of path 1 for the hive to tip, before lowering the match
    // loader and firing.
    private static final double PATH1_WAIT_MS = 4000;
    // The follower reports a new path as complete until its first update, so wait that out.
    private static final double PATH_START_WAIT_MS = 100;
    // On paths 2 to 5, the robot moves on once it has been slower than STUCK_SPEED (inches per second)
    // for STUCK_MS, even if the path isn't done. These paths are short and slow, so waiting for the
    // follower to call them done can take much longer than the driving, or never end if the robot is
    // pushed up against something short of the end.
    private static final double STUCK_SPEED = 2;
    private static final double STUCK_MS = 300;

    // Last time the robot was moving faster than STUCK_SPEED, in OpMode seconds.
    private double lastMovingTime = 0;

    private final AssetsComplimentaryPaths paths = new AssetsComplimentaryPaths();

    private Robot robot;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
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
                // Waits for the hive to tip before firing.
                Commands.waitMs(PATH1_WAIT_MS),
                Commands.instant(robot.matchLoader::load),
                shoot(),
                // The match loader stays down while intaking along paths 2 to 5.
                Groups.deadline(
                        Groups.sequential(
                                driveUntilStuck(paths.path2()),
                                driveUntilStuck(paths.path3()),
                                driveUntilStuck(paths.path4()),
                                driveUntilStuck(paths.path5())
                        ),
                        robot.intake.inCommand()
                ),
                shoot(),
                Commands.instant(() -> {
                    robot.matchLoader.retract();
                    robot.intake.stop();
                }),
                drive(paths.path6()),
                // aimCommand only adjusts the flywheel while it's spinning, so it stays stopped.
                robot.flywheel.stopCommand()
        ).schedule();
    }

    // Fires AUTO_SHOT_COUNT balls, one each time the flywheel is at speed and the aim is ready.
    private Command shoot() {
        return robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.ASSETS_COMPLIMENTARY_FEED_MS);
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
        telemetry.addData("Turret Target", robot.turret.getTargetAngle());
        telemetry.addData("Loop ms", robot.getLoopMs());
        telemetry.addData("Battery V", robot.flywheel.getBatteryVoltage());
    }
}
