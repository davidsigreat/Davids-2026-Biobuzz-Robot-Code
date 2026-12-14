package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.RobotConstants;

// Moves the match loader servo to a position picked on gamepad1, for finding the load and retract
// positions. Starts at MATCH_LOADER_RETRACT_POSITION.
//   dpad up/down: position up/down by STEP
@TeleOp(name = "Match Loader Servo Test", group = "Test")
public class MatchLoaderServoTest extends OpMode {

    private static final double STEP = 0.01;

    private Servo servo;
    private double position = RobotConstants.MATCH_LOADER_RETRACT_POSITION;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, RobotConstants.MATCH_LOADER_NAME);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) {
            position += STEP;
        } else if (gamepad1.dpadDownWasPressed()) {
            position -= STEP;
        }
        position = Range.clip(position, 0.0, 1.0);
        servo.setPosition(position);

        telemetry.addData("Position", "%.3f", position);
        telemetry.addData("Load preset", RobotConstants.MATCH_LOADER_LOAD_POSITION);
        telemetry.addData("Retract preset", RobotConstants.MATCH_LOADER_RETRACT_POSITION);
        telemetry.update();
    }
}
