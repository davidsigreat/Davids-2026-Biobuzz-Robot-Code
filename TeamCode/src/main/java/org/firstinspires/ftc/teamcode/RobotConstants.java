package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import io.github.davidsigreat.volta.configs.NeutralMode;
import io.github.davidsigreat.volta.configs.SlotConfig;

// One place for device names and robot settings. Pedro's tuner output stays in pedro/Constants.java.
//
// Names must match the Robot Configuration exactly, including capitals. Ports are chosen in the
// Robot Configuration, not in code, so the port comments are only a record of the wiring.
//
// Non-final values can be edited live from Panels. Those edits reset on restart, so copy keepers here.
@Configurable
public class RobotConstants {

    // How often to draw on Panels and send it telemetry, in MS. Every loop costs loop time for no gain.
    public static double PANELS_INTERVAL_MS = 100;
    // The longest loop time a control loop will use, in seconds. The first loop's time includes all of
    // init, which would otherwise look like one huge step.
    public static double MAX_LOOP_SECONDS = 0.1;

    // Drivetrain
    public static final String FRONT_LEFT_NAME = "FL";   // Control Hub motor 0
    public static final String FRONT_RIGHT_NAME = "FR";  // Control Hub motor 1
    public static final String BACK_LEFT_NAME = "BL";    // Control Hub motor 2
    public static final String BACK_RIGHT_NAME = "BR";   // Control Hub motor 3
    public static final String PINPOINT_NAME = "PinPoint";  // Control Hub I2C bus 1
    // For the corner pose reset and the Panels drawing. Front and back are measured from the center of rotation, which is
    // behind the middle of the robot. Width is side to side.
    public static double ROBOT_CENTER_TO_FRONT_INCHES = 10.311061;
    public static double ROBOT_CENTER_TO_BACK_INCHES = 7.59375;
    public static double ROBOT_WIDTH_INCHES = 13;
    // Which way stick up drives in TeleOp. 0 is toward +x, -90 is toward +y, 90 is toward -y, 180 is toward -x.
    // 180 since poses are written for the red side: stick up drives toward -x.
    public static double FIELD_CENTRIC_OFFSET_DEGREES = 180;

    /**
     * Aiming
     * Red's two seesaw goals in Pedro's coordinates: the old blue goals turned 180 degrees about the
     * middle of the 141.5 inch field (FieldMath.FIELD_SIZE), so x becomes 141.5 - x and y becomes
     * 141.5 - y. These work on blue too, because the field is the same when rotated 180 degrees.
     * Goal 1 is the one above GOAL_SPLIT_Y.
     */
    public static double RED_GOAL_1_X = 57.85;
    public static double RED_GOAL_1_Y = 81.22;
    public static double RED_GOAL_2_X = 57.85;
    public static double RED_GOAL_2_Y = 59.28;

    // The robot tracks goal 1 above this y and goal 2 at or below it. The middle of the field.
    public static double GOAL_SPLIT_Y = 70.75; //Middle

    // Flywheel RPM at a distance from the goal in inches:
    // (SHOT_RPM_BASE * SHOT_RPM_GROWTH ^ distance) * SHOT_RPM_MULTIPLIER - SHOT_RPM_OFFSET.
    // Exponential fit to tested shots. MULTIPLIER and OFFSET are trims on top of the fit.
    public static double SHOT_RPM_BASE = 2451.53923;
    public static double SHOT_RPM_GROWTH = 1.00458;
    public static double SHOT_RPM_MULTIPLIER = 1.0;
    public static double SHOT_RPM_OFFSET = 100.0;


    // The robot won't shoot this close to the goal, or closer.
    public static double MIN_SHOT_DISTANCE_INCHES = 10;

    // Shooting on the move (ShotSolver). Off aims straight at the goal, the way it did before.
    public static boolean SHOOT_ON_MOVE = true;
    // Seconds a shot is in the air: TOF_BASE_SECONDS + TOF_SECONDS_PER_INCH * distance. Estimated from a
    // drag model: 25 g, 2.8 in pollen, launched at 70 degrees from about 14 in up, caught on the way down
    // at about 46 in (the CELL opening). Depends mostly on the launch angle: 60 degrees is about
    // 0.19 + 0.0068, 80 degrees about 0.58 + 0.0116. Replace with measured values: film shots at high
    // frame rate and count frames from leaving the shooter to the goal.
    // Measured high lob: y = 0.0165026x + 0.427357 (x inches, y seconds).
    // The solver's virtual target iteration only settles while TOF_SECONDS_PER_INCH * speed < 1, so at
    // 0.0165 it diverges above about 60 in/s.
    public static double TOF_BASE_SECONDS = 0.1;
    public static double TOF_SECONDS_PER_INCH = 0.0165026;
    // How far ahead to predict the pose, for the loop and actuation delay. If moving shots land behind
    // the direction of travel, raise it. If they land ahead, lower it. Tuned when the aim used last
    // loop's pose; Robot.update() now aims from this loop's, so it likely wants one loop time less.
    public static double SHOT_LATENCY_SECONDS = 0.0;
    // How much the turret leads a swinging aim, for the time the servos take to reach a new position.
    // Tune by spinning in place: if the turret trails the goal, raise it. If it overshoots, lower it.
    public static double TURRET_SERVO_LAG_SECONDS = 0.05;
    public static int SHOT_SOLVER_ITERATIONS = 3;
    // Velocity smoothing per loop, 0 to 1. 1 is no smoothing. Jittery aim: lower it. Laggy aim: raise it.
    public static double VELOCITY_FILTER = 0.6;
    // Pinpoint should report field-frame velocity. If the virtual target (white dot on Panels) swings
    // around when the robot turns while driving straight, it's robot frame: set this true.
    public static boolean VELOCITY_IN_ROBOT_FRAME = false;
    // Only feed when the goal is in the turret's reach and the turret has caught up to its command.
    // Off feeds on flywheel speed and distance alone, as before.
    public static boolean FIRE_GATE = true;
    // How far the turret can be from its command and still fire, in degrees.
    public static double TURRET_AIM_TOLERANCE_DEGREES = 3;
    // Turret top speed, for estimating where it is. Starting guess for an Axon MAX at 1:1 under load.
    // Measure it: time a 180 degree swing in Turret Angle Check.
    public static double TURRET_SLEW_DEGREES_PER_SECOND = 400;

    // Flywheel
    public static final String FLYWHEEL_LEFT_NAME = "Shooter1";   // Expansion Hub motor 1 + encoder 1
    public static final String FLYWHEEL_RIGHT_NAME = "Shooter2";  // Expansion Hub motor 0
    public static final DcMotorSimple.Direction FLYWHEEL_LEFT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction FLYWHEEL_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    // COAST so the wheel spins down on its own instead of braking against the motor.
    public static final NeutralMode FLYWHEEL_NEUTRAL_MODE = NeutralMode.COAST;
    // goBILDA bare 6000 RPM motor, geared 1:1 to the wheel.
    public static final double FLYWHEEL_TICKS_PER_REV = 28;
    public static double FLYWHEEL_RPM_TOLERANCE = 50;
    public static double FLYWHEEL_SHOOT_RPM = 3000;
    // How long the stopper stays open per shot in Robot.shoot(). Starting guess until tested.
    public static double SHOOT_FEED_MS = 700;
    public static int AUTO_SHOT_COUNT = 4;
    // Top speed on Cycle Auto's intake path, as a fraction of the robot's top speed.
    public static double AUTO_PATH1_SPEED = 0.75;
    // Cycle Auto 2 only. Stopper open time per shot, top speed on path 4 as a fraction of the robot's
    // top speed, and how long after path 4 starts the robot moves on to path 5, done or not.
    public static double AUTO2_SHOOT_FEED_MS = 350;
    public static double AUTO2_PATH4_SPEED = 0.5;
    public static double AUTO2_PATH4_TIME_MS = 4000;
    // TwoTipPark auto only. How long the stopper stays open, in one go, for the whole first volley, and
    // the stopper open time per ball on the second, slower volley, which gives the match loader time
    // to feed each one.
    public static double TWO_TIP_PARK_FIRST_OPEN_MS = 2200;
    public static double TWO_TIP_PARK_SECOND_FEED_MS = 450;
    // TwoTipPark auto only. Top speed on paths 2 and 6, as a fraction of the robot's top speed.
    public static double TWO_TIP_PARK_PATH2_SPEED = 0.6;
    public static double TWO_TIP_PARK_PATH6_SPEED = 0.5;
    // ThreeTip auto only. Same meanings as the TwoTipPark ones above, starting from the same values.
    public static double THREE_TIP_FIRST_OPEN_MS = 2200;
    public static double THREE_TIP_SECOND_FEED_MS = 450;
    public static double THREE_TIP_PATH2_SPEED = 0.6;
    public static double THREE_TIP_PATH6_SPEED = 0.5;
    // ThreeTip only. How long the stopper stays open, in one go, for the third volley after path 10.
    public static double THREE_TIP_THIRD_OPEN_MS = 2200;
    // ThreeTip only. How long the stopper stays open, in one go, for the fourth volley after path 12.
    public static double THREE_TIP_FOURTH_OPEN_MS = 2200;
    // Assets Complimentary auto only. Stopper open time per ball on both volleys, which are fired with
    // the match loader down, so it has time to feed each one. Starts from TwoTipPark's second volley.
    public static double ASSETS_COMPLIMENTARY_FEED_MS = 450;
    // Assets Complimentary auto only. Top speed on the intake paths 2 to 5, as a fraction of the robot's top speed.
    public static double ASSETS_COMPLIMENTARY_INTAKE_SPEED = 0.75;
    // Solo auto only. Top speed on the second half of path 2 into the corner, as a fraction of the
    // robot's top speed. The first half runs at full speed.
    public static double SOLO_CORNER_SPEED = 0.8;
    // Solo auto only. Stopper open time per ball on the preload volley: 4 balls take about 700 ms of
    // feeding in all, against 2800 ms at SHOOT_FEED_MS (700).
    public static double SOLO_FIRST_FEED_MS = 175;
    // Solo auto only. Stopper open time per ball on the second volley, after path 3.
    public static double SOLO_SECOND_FEED_MS = 175;
    // Solo auto only. Stopper open time per ball on the third and fourth volleys.
    public static double SOLO_FEED_MS = 175;
    // 2.5 Tip Solo auto only. Stopper open time per ball on the preload volley: 4 balls take about
    // 700 ms of feeding in all, 300 ms less than 2 Tip Solo.
    public static double TWO_HALF_TIP_FIRST_FEED_MS = 175;
    // 2.5 Tip Solo auto only. Stopper open time per ball on the second volley, after path 3.
    public static double TWO_HALF_TIP_SECOND_FEED_MS = 175;
    // 2.5 Tip Solo auto only. Stopper open time per ball on the third and fourth volleys.
    public static double TWO_HALF_TIP_FEED_MS = 175;
    // 3 Tip Solo auto only. Stopper open time per ball on every volley.
    public static double THREE_TIP_SOLO_FEED_MS = 175;
    // 3 Tip Solo auto only. Stopper open time per ball on the 2nd and 3rd volleys: 250 ms more per
    // volley than THREE_TIP_SOLO_FEED_MS, spread over the 4 balls.
    public static double THREE_TIP_SOLO_MID_FEED_MS = 237.5;
    // 3 Tip Solo auto only. Top speed on path 9 up the left wall, as a fraction of the robot's top speed.
    public static double THREE_TIP_SOLO_PATH9_SPEED = 0.95;
    // Solo auto only. Top speed on the wall intake paths 8 to 10, as a fraction of the robot's top speed.
    public static double SOLO_WALL_INTAKE_SPEED = 0.85;
    // Flywheel gains in volts, by RPM: volts = kS + kV * rpm + kA * rpmPerSecond + kP * rpmError
    // + kI * rpmError * seconds + kD * rpmErrorPerSecond. Volta divides them by the battery
    // voltage, so the same gains give the same speed on a full or a flat battery.
    // kA does nothing: the flywheel steps to its target with no ramp, so it never asks for an
    // acceleration. Kept so the SysId numbers stay together.
    // kS, kV, kA, kP, kD: from Flywheel SysId on 2026-12-09 (battery 12.62 V at start, R squared
    // 0.9967, time constant 0.992 s, delay 0.071 s). Much lower kP and the wheel can settle outside
    // FLYWHEEL_RPM_TOLERANCE, so shootCommand waits forever. kI: unused so far.
    public static SlotConfig FLYWHEEL_GAINS = new SlotConfig(
            0.006,    // kP
            0,          // kI
            0.00004,  // kD
            0.76,     // kS
            0.002136,   // kV
            0.001915);  // kA
    // Smooths the error rate for kD, since the 28 tick encoder is noisy. 1 is no smoothing.
    public static double FLYWHEEL_D_FILTER = 0.3;
    // Skips a motor write when the power moved less than this, since each Expansion Hub write costs
    // loop time. 0.006 is about 0.076 V at 12.6 V, or 12 RPM of error through kP: above the encoder
    // noise, so the closed loop doesn't write both motors every run, and inside FLYWHEEL_RPM_TOLERANCE.
    public static double FLYWHEEL_POWER_DEADBAND = 0.006;
    // Runs the flywheel control (encoder read and motor writes) at most this often. The wheel's time
    // constant is about 1 s, so 50 Hz is plenty, and the loops in between skip the Expansion Hub.
    public static double FLYWHEEL_UPDATE_PERIOD_SECONDS = 0.02;
    // Far below the target the flywheel gets FLYWHEEL_BANG_BANG_ON_POWER, far above it gets
    // FLYWHEEL_BANG_BANG_OFF_POWER, and within FLYWHEEL_BANG_BANG_RPM it holds the target with
    // FLYWHEEL_GAINS.
    // How far from the target the wheel switches to the closed loop, in RPM. Too small and the wheel
    // overshoots on momentum from full power; too large and the slower closed loop does more of
    // the climb.
    public static double FLYWHEEL_BANG_BANG_RPM = 150;
    // Power, -1 to 1, when the wheel is more than FLYWHEEL_BANG_BANG_RPM below the target.
    public static double FLYWHEEL_BANG_BANG_ON_POWER = 1;
    // Power, -1 to 1, when the wheel is more than FLYWHEEL_BANG_BANG_RPM above the target. Negative
    // drives against the spin to slow it faster than coasting; 0 coasts.
    public static double FLYWHEEL_BANG_BANG_OFF_POWER = -0.125;

    // Intake
    public static final String INTAKE1_NAME = "Intake1";  // Expansion Hub motor 2
    public static final String INTAKE2_NAME = "Intake2";  // Expansion Hub motor 3
    // Both motors share a gearbox, so they must turn it the same way, or they will fight.
    public static final DcMotorSimple.Direction INTAKE1_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction INTAKE2_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotor.ZeroPowerBehavior INTAKE_ZERO_POWER = DcMotor.ZeroPowerBehavior.BRAKE;
    public static double INTAKE_IN_PERCENT = 100;
    public static double INTAKE_OUT_PERCENT = -75;
    public static double INTAKE_SHOOT_PERCENT = 80;
    // Before the stopper first opens in a volley, the intake runs slowly for SHOOT_INTAKE_LEAD_MS to
    // settle game pieces up against the stopper. Then it runs at INTAKE_SHOOT_PERCENT while shooting.
    public static double INTAKE_SHOOT_LEAD_PERCENT = 30;
    public static double SHOOT_INTAKE_LEAD_MS = 250;

    // Turret
    public static final String TURRET1_NAME = "Turret1";  // Control Hub servo 0
    public static final String TURRET2_NAME = "Turret2";  // Control Hub servo 2
    // Neutral, travel limits and inversion are set on each servo with the Axon Programmer MK2, so both
    // servos match here. They drive the same turret, so they must turn it the same way or they will fight.
    public static final Servo.Direction TURRET1_DIRECTION = Servo.Direction.FORWARD;
    public static final Servo.Direction TURRET2_DIRECTION = Servo.Direction.FORWARD;
    // The Axon MAX MK2's full signal range, wider than the SDK's default 600-2400 us.
    public static final double TURRET_PWM_MIN_US = 500;
    public static final double TURRET_PWM_MAX_US = 2500;
    // Turret degrees across servo positions 0 to 1. Starting guess: 0.175 deg/us over the 2000 us
    // signal range, geared 1:1. Measure this once the servos are programmed.
    public static double TURRET_SERVO_RANGE_DEGREES = 350;
    public static double TURRET_CENTER_POSITION = 0.5;
    // 0 is the back of the robot and + is clockwise seen from above. The turret can reach 180 each way,
    // so these stop just short of that.
    public static double TURRET_MIN_ANGLE = -175;
    public static double TURRET_MAX_ANGLE = 175;
    public static double TURRET_STEP_DEGREES = 5;
    // How far the turret's pivot sits ahead of the center of rotation, negative if behind. It's centered
    // side to side. Aiming and shot distance are measured from this point.
    public static double TURRET_FORWARD_OFFSET_INCHES = 0.65625;
    // Skips a servo write when the angle moved less than this, since each write costs loop time. One
    // microsecond of servo signal is about 0.18 degrees, so smaller changes barely move it anyway.
    public static double TURRET_WRITE_DEADBAND_DEGREES = 0.2;
    // The shortest time between servo writes. The hub sends a servo pulse every 20 ms, so writing
    // faster only replaces positions before they go out. A bit under 20 ms so no frame is skipped.
    public static double TURRET_MIN_WRITE_INTERVAL_SECONDS = 0.015;
    // When the target crosses the blind zone behind the limits, the turret holds at the limit it's at,
    // and only swings the long way round to the other limit once the target is this far past it. Stops
    // it swinging back and forth when the target sits near +-180.
    public static double TURRET_WRAP_HYSTERESIS_DEGREES = 15;
    // How long it holds before swinging anyway, in seconds. A target that stays just past the far limit
    // this long is really there, not noise, and holding would leave the turret off target for good.
    public static double TURRET_WRAP_HOLD_SECONDS = 0.5;

    // Stopper
    public static final String STOPPER_NAME = "Stopper";  // Control Hub servo 1
    public static double STOPPER_OPEN_POSITION = 0.6;
    public static double STOPPER_CLOSED_POSITION = 0.35;

    // Match loader
    public static final String MATCH_LOADER_NAME = "MatchLoader";  // Control Hub servo 3
    public static double MATCH_LOADER_LOAD_POSITION = 0.450;     // down
    public static double MATCH_LOADER_RETRACT_POSITION = 0.750;  // up
}