package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.commands.Commands;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;

// Drive, intake and shoot only. The flywheel RPM is set by hand with the dpad, not from odometry, so
// shots can be tested at a chosen RPM. The turret still auto aims from odometry, and the distance to
// the goal is shown alongside.
//
// Everything is on gamepad1. The sticks drive field-centric, like Drive:
//   left trigger (hold): intake
//   right trigger (hold): shoot once the flywheel is at speed and the goal is far enough away
//   A: flywheel on/off
//   dpad left/right: target RPM down/up by RPM_STEP
//   dpad down or back (share on PS): reset the pose, with the robot pushed square into a corner
@TeleOp(name = "Simple Shoot")
public class SimpleShootTeleOp extends OpMode {

    private static final double RPM_STEP = 50;

    private Robot robot;

    private Command intakeIn;
    private Command feed;

    private double targetRpm = RobotConstants.FLYWHEEL_SHOOT_RPM;
    private boolean flywheelOn = false;

    @Override
    public void init() {
        robot = new Robot(hardwareMap);
        intakeIn = robot.intake.inCommand();
        feed = robot.feedCommand();
    }

    @Override
    public void start() {
        robot.home();
        // false: the turret aims, but this OpMode sets the flywheel RPM itself.
        robot.aimCommand(false).schedule();

        // Same signs as Drive: Pedro is +lateral = left, +turn = CCW, so stick right is negated.
        Commands.infinite(() -> robot.follower.manual(ManualDrive.fieldCentric(
                gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                robot.follower.pose().heading(),
                Math.toRadians(RobotConstants.FIELD_CENTRIC_OFFSET_DEGREES)
        ))).requiring(robot.follower).schedule();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed()) {
            targetRpm += RPM_STEP;
        } else if (gamepad1.dpadLeftWasPressed()) {
            targetRpm = Math.max(targetRpm - RPM_STEP, RPM_STEP);
        }

        if (gamepad1.aWasPressed()) {
            flywheelOn = !flywheelOn;
        }

        if (flywheelOn) {
            robot.flywheel.setTargetRpm(targetRpm);
        } else {
            robot.flywheel.stop();
        }

        if (gamepad1.leftTriggerWasPressed()) {
            intakeIn.schedule();
        } else if (gamepad1.leftTriggerWasReleased()) {
            intakeIn.cancel();
        }

        if (gamepad1.rightTriggerWasPressed()) {
            feed.schedule();
        } else if (gamepad1.rightTriggerWasReleased()) {
            feed.cancel();
        }

        if (gamepad1.backWasPressed() || gamepad1.dpadDownWasPressed()) {
            robot.resetPoseToCorner();
            gamepad1.rumble(300);
        }

        robot.update();

        telemetry.addData("Distance To Goal", "%.1f in", robot.distanceToGoal());
        telemetry.addData("Set RPM (dpad L/R)", "%.0f", targetRpm);
        telemetry.addData("Flywheel RPM", "%.0f", robot.flywheel.getRpm());
        telemetry.addData("Flywheel Target RPM", "%.0f", robot.flywheel.getTargetRpm());
        telemetry.addData("Flywheel At Speed", robot.flywheel.atSpeed());
    }
}
