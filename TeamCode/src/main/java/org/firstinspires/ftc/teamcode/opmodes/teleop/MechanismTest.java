package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.MatchLoader;
import org.firstinspires.ftc.teamcode.subsystems.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

// Tests each mechanism without the drivetrain or Pedro, so it works before Foresight is tuned.
// Everything is on gamepad1:
//   right bumper: intake in        left bumper: intake out
//   A: flywheel on/off             dpad up/down: change flywheel test RPM
//   X (hold): open stopper         B (hold): match loader
//   dpad left/right: step turret   Y: center turret
// For tuning the flywheel, the Panels Graph tab can plot Flywheel Target RPM against Flywheel RPM,
// with Flywheel Error RPM and Flywheel Volts.
@TeleOp(name = "Mechanism Test", group = "Test")
public class MechanismTest extends OpMode {

    private static final double START_RPM = 1000;
    private static final double MAX_RPM = 6000;
    private static final double RPM_STEP = 50;

    private Intake intake;
    private Flywheel flywheel;
    private Turret turret;
    private Stopper stopper;
    private MatchLoader matchLoader;

    private double testRpm = START_RPM;
    private boolean flywheelOn = false;
    private TelemetryManager panelsTelemetry;

    @Override
    public void init() {
        intake = new Intake(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        turret = new Turret(hardwareMap);
        stopper = new Stopper(hardwareMap);
        matchLoader = new MatchLoader(hardwareMap);
        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
    }

    @Override
    public void loop() {
        if (gamepad1.right_bumper) {
            intake.in();
        } else if (gamepad1.left_bumper) {
            intake.out();
        } else {
            intake.stop();
        }

        if (gamepad1.dpadUpWasPressed()) {
            testRpm = Math.min(testRpm + RPM_STEP, MAX_RPM);
        } else if (gamepad1.dpadDownWasPressed()) {
            testRpm = Math.max(testRpm - RPM_STEP, RPM_STEP);
        }

        if (gamepad1.aWasPressed()) {
            flywheelOn = !flywheelOn;
        }

        if (flywheelOn) {
            flywheel.setTargetRpm(testRpm);
        } else {
            flywheel.stop();
        }
        flywheel.update();

        if (gamepad1.x) {
            stopper.open();
        } else {
            stopper.close();
        }

        if (gamepad1.b) {
            matchLoader.load();
        } else {
            matchLoader.retract();
        }

        if (gamepad1.dpadLeftWasPressed()) {
            turret.setAngle(turret.getTargetAngle() + RobotConstants.TURRET_STEP_DEGREES);
        } else if (gamepad1.dpadRightWasPressed()) {
            turret.setAngle(turret.getTargetAngle() - RobotConstants.TURRET_STEP_DEGREES);
        } else if (gamepad1.yWasPressed()) {
            turret.setAngle(0);
        }
        // Sends a write the turret held back for its minimum write interval.
        turret.update();

        // Sent to both Panels and the Driver Station. Numbers can be graphed in Panels.
        double rpm = flywheel.getRpm();
        double targetRpm = flywheel.getTargetRpm();
        panelsTelemetry.addData("Flywheel Test RPM", testRpm);
        panelsTelemetry.addData("Flywheel On", flywheelOn);
        panelsTelemetry.addData("Flywheel Target RPM", targetRpm);
        panelsTelemetry.addData("Flywheel RPM", rpm);
        panelsTelemetry.addData("Flywheel Error RPM", targetRpm - rpm);
        panelsTelemetry.addData("Flywheel Volts", flywheel.getVolts());
        panelsTelemetry.addData("Flywheel Power", flywheel.getPower());
        panelsTelemetry.addData("Flywheel At Speed", flywheel.atSpeed());
        panelsTelemetry.addData("Turret Target", turret.getTargetAngle());
        panelsTelemetry.update(telemetry);
    }
}
