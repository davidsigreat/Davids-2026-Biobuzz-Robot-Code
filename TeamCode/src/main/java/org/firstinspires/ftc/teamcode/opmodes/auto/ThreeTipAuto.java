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

// Drives path 1 and fires the preloads. Then intakes along paths 2 and 3 (into the corner), path 4,
// and the first half of path 5 up the field, where the intake stops. At the end of path 5, lowers the
// match loader and fires again more slowly, then intakes along path 6 and fires continuously for
// FINAL_SHOOT_MS. Then drives path 7; a third of the way along, the match loader goes up and the
// intake starts. It keeps intaking along paths 8 and 9 (into the left wall) and the first half of
// path 10. At the end of path 10 it lowers the match loader and fires the third volley, then intakes
// along path 11, waits there PATH11_INTAKE_WAIT_MS still intaking, and intakes along the first half of
// path 12, where the match loader goes up and the intake stops. At the end of path 12 it fires the
// fourth volley, stops the flywheel, and drives path 13 to finish. The turret and flywheel track the
// goal from the robot's pose the whole time, except while driving to a shooting spot: then they aim
// from that spot (see preAim), so the turret is pointed and the flywheel at speed on arrival.
@Autonomous(name = "ThreeTip", preselectTeleOp = "Drive")
public class ThreeTipAuto extends OpMode {

    // How long the stopper stays open and the intake feeds after path 6, firing whatever comes through.
    private static final double FINAL_SHOOT_MS = 2500;
    // How far along path 5 the intake stops, as a fraction of its length.
    private static final double PATH5_INTAKE_STOP = 0.5;
    // How far along path 7 the match loader goes back up and the intake starts, as a fraction of its
    // length.
    private static final double PATH7_LOADER_UP = 1.0 / 3.0;
    // How far along path 10 the intake stops, as a fraction of its length.
    private static final double PATH10_INTAKE_STOP = 0.5;
    // How long the robot waits at the end of path 11, still intaking, before path 12.
    private static final double PATH11_INTAKE_WAIT_MS = 2000;
    // How far along path 12 the match loader goes up and the intake stops, as a fraction of its length.
    private static final double PATH12_INTAKE_STOP = 0.5;
    // The follower reports a new path as complete until its first update, so wait that out.
    private static final double PATH_START_WAIT_MS = 100;
    // On paths 2, 3, 6, 8 and 9, the robot moves on to the next step once it has been slower than
    // STUCK_SPEED (inches per second) for STUCK_MS, even if the path isn't done. For pushing into a wall.
    private static final double STUCK_SPEED = 2;
    private static final double STUCK_MS = 500;

    // Last time the robot was moving faster than STUCK_SPEED, in OpMode seconds.
    private double lastMovingTime = 0;

    private final ThreeTipPaths paths = new ThreeTipPaths();

    private Robot robot;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        // Aim straight at the goal. The robot shoots standing still in this auto, and shoot-on-move
        // made the turret shake from speed noise while it held position.
        robot.allowShootOnMove = false;
        // Setting the pose moves nothing, so it's safe before the match. The first loop after start
        // then aims and picks the shot RPM from the right place.
        robot.follower.setPose(paths.start());
        // The turret is on servos, so it can turn to face the goal before the match, like the other
        // servos settle in init. It starts the match already aimed.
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
                preAim(paths.volley1Pose()),
                robot.flywheel.spinUpCommand(robot.shotRpm()),
                drive(paths.path1()),
                endPreAim(),
                Commands.waitUntil(robot.flywheel::atSpeed),
                shoot(RobotConstants.THREE_TIP_FIRST_OPEN_MS),
                Groups.deadline(
                        Groups.sequential(
                                driveUntilStuck(paths.path2()),
                                driveUntilStuck(paths.path3()),
                                drive(paths.path4()),
                                preAim(paths.volley2Pose()),
                                startPathUntil(paths.path5(), PATH5_INTAKE_STOP)
                        ),
                        robot.intake.inCommand()
                ),
                Commands.waitUntil(() -> !robot.follower.isBusy()),
                endPreAim(),
                Commands.instant(robot.matchLoader::load),
                robot.shootCommand(RobotConstants.AUTO_SHOT_COUNT, RobotConstants.THREE_TIP_SECOND_FEED_MS),
                // Shooting already runs the intake and stops it when done, so turn it back on.
                Commands.instant(robot.intake::in),
                preAim(paths.burstPose()),
                driveUntilStuck(paths.path6()),
                endPreAim(),
                // Feeds nonstop instead of waiting for speed and aim before each ball like shoot().
                robot.intakeLeadCommand(),
                Groups.deadline(
                        Commands.waitMs(FINAL_SHOOT_MS),
                        robot.stopper.openCommand(),
                        robot.intake.shootCommand()
                ),
                startPathUntil(paths.path7(), PATH7_LOADER_UP),
                Commands.instant(robot.matchLoader::retract),
                Groups.deadline(
                        Groups.sequential(
                                Commands.waitUntil(() -> !robot.follower.isBusy()),
                                driveUntilStuck(paths.path8()),
                                driveUntilStuck(paths.path9()),
                                preAim(paths.volley3Pose()),
                                startPathUntil(paths.path10(), PATH10_INTAKE_STOP)
                        ),
                        robot.intake.inCommand()
                ),
                Commands.waitUntil(() -> !robot.follower.isBusy()),
                endPreAim(),
                Commands.instant(robot.matchLoader::load),
                shoot(RobotConstants.THREE_TIP_THIRD_OPEN_MS),
                Groups.deadline(
                        Groups.sequential(
                                drive(paths.path11()),
                                Commands.waitMs(PATH11_INTAKE_WAIT_MS),
                                preAim(paths.volley4Pose()),
                                startPathUntil(paths.path12(), PATH12_INTAKE_STOP)
                        ),
                        robot.intake.inCommand()
                ),
                Commands.instant(robot.matchLoader::retract),
                Commands.waitUntil(() -> !robot.follower.isBusy()),
                endPreAim(),
                shoot(RobotConstants.THREE_TIP_FOURTH_OPEN_MS),
                // aimCommand only adjusts the flywheel while it's spinning, so it stays stopped.
                robot.flywheel.stopCommand(),
                drive(paths.path13())
        ).schedule();
    }

    // The first and third volleys: the intake runs slowly against the closed stopper for at least the
    // lead time and until the flywheel is at speed and aimed, then the stopper opens once for openMs
    // with the intake at shooting speed, firing everything through.
    private Command shoot(double openMs) {
        return Groups.sequential(
                Groups.deadline(
                        Groups.sequential(
                                Commands.waitMs(RobotConstants.SHOOT_INTAKE_LEAD_MS),
                                Commands.waitUntil(() -> robot.flywheel.atSpeed() && robot.aimReady())
                        ),
                        robot.intake.shootLeadCommand()
                ),
                Groups.deadline(
                        Commands.waitMs(openMs),
                        robot.stopper.openCommand(),
                        robot.intake.shootCommand()
                )
        );
    }

    // From here until endPreAim, the turret and flywheel aim as if the robot were already at pose.
    private Command preAim(Pose pose) {
        return Commands.instant(() -> robot.aimFrom(pose));
    }

    // Back to aiming from where the robot really is, for small corrections once it has arrived.
    private Command endPreAim() {
        return Commands.instant(robot::clearAimFrom);
    }

    // Follows the path and finishes when the robot settles on its end pose, or once it has been
    // nearly still for STUCK_MS, such as when it's pushed up against a wall short of the end.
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
    // finishes 97.5% of the way along the path, while the robot is still moving. Pedro stops being busy
    // once settled, or after its 100 ms timeout, so this can't get stuck here.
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
        telemetry.addData("Flywheel At Speed", robot.flywheel.atSpeed());
        telemetry.addData("Turret Target", robot.turret.getTargetAngle());
        telemetry.addData("Goal In Turret Range", robot.goalInTurretRange());
        telemetry.addData("Distance To Goal", robot.distanceToGoal());
        // For finding why driving is slow: a long loop, low battery, or a low top speed.
        telemetry.addData("Loop ms", robot.getLoopMs());
        telemetry.addData("Loop Breakdown ms", "sched %.1f  mech %.1f  follower %.1f  panels %.1f",
                robot.getSchedulerMs(), robot.getMechanismsMs(), robot.getFollowerMs(), robot.getPanelsMs());
        telemetry.addData("Speed (in/s)", "%.1f", Math.hypot(robot.getVx(), robot.getVy()));
        telemetry.addData("Battery V", robot.flywheel.getBatteryVoltage());
    }
}
