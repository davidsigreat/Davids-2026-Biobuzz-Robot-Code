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

    // How often to draw on Panels and send it telemetry, in ms. Every loop costs loop time for no gain.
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
    public static double FIELD_CENTRIC_OFFSET_DEGREES = 0;

    /**
     * Aiming
     * Blue's two seesaw goals in Pedro's coordinates. These work on red too, because the field is the
     * same when rotated 180 degrees.
     */
    public static double BLUE_GOAL_1_X = 84.0;
    public static double BLUE_GOAL_1_Y = 89.5;
    public static double BLUE_GOAL_2_X = 84.0;
    public static double BLUE_GOAL_2_Y = 52.0;

    // The robot tracks goal 1 above this y and goal 2 at or below it. The middle of the field.
    public static double GOAL_SPLIT_Y = 70.75; //Middle

    // Flywheel RPM at a distance from the goal in inches: SHOT_RPM_BASE * SHOT_RPM_GROWTH ^ distance.
    // Fitted to tested shots.
    public static double SHOT_RPM_BASE = 2485.15597;
    public static double SHOT_RPM_GROWTH = 1.00579;
    public static double SHOT_RPM_MULTIPLIER = 1.0;

    // The robot won't shoot this close to the goal, or closer.
    public static double MIN_SHOT_DISTANCE_INCHES = 24;

    // Shooting on the move (ShotSolver). Off aims straight at the goal, the way it did before.
    public static boolean SHOOT_ON_MOVE = true;
    // Seconds a shot is in the air: TOF_BASE_SECONDS + TOF_SECONDS_PER_INCH * distance. Starting guess
    // until measured: film shots at high frame rate and count frames from leaving the shooter to the goal.
    public static double TOF_BASE_SECONDS = 0.15;
    public static double TOF_SECONDS_PER_INCH = 0.003;
    // How far ahead to predict the pose, for the loop and actuation delay. If moving shots land behind
    // the direction of travel, raise it. If they land ahead, lower it.
    public static double SHOT_LATENCY_SECONDS = 0.03;
    // How much the turret leads a swinging aim, for the time the servos take to reach a new position.
    // Tune by spinning in place: if the turret trails the goal, raise it. If it overshoots, lower it.
    public static double TURRET_SERVO_LAG_SECONDS = 0.05;
    public static int SHOT_SOLVER_ITERATIONS = 3;
    // Velocity smoothing per loop, 0 to 1. 1 is no smoothing. Jittery aim: lower it. Laggy aim: raise it.
    public static double VELOCITY_FILTER = 0.3;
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
    // Flywheel gains in volts, by RPM: volts = kS + kV * rpm + kA * rpmPerSecond + kP * rpmError
    // + kI * rpmError * seconds + kD * rpmErrorPerSecond. Volta divides them by the battery
    // voltage, so the same gains give the same speed on a full or a flat battery.
    // kS, kV, kA: copy from Flywheel SysId. These are the old power gains times 12.5 V, a guess at the
    // battery when they were measured, so rerun SysId to replace them.
    // kP, kD: hand set. Much lower kP and the wheel can settle outside FLYWHEEL_RPM_TOLERANCE, so
    // shootCommand waits forever. kI: unused so far.
    public static SlotConfig FLYWHEEL_GAINS = new SlotConfig(
            0.00681,    // kP
            0,          // kI
            0.0000288,  // kD
            0.454,      // kS
            0.00216,    // kV
            0.00212);   // kA
    // How fast the loop's setpoint climbs to the target, which is what gives kA something to act on.
    public static double FLYWHEEL_RAMP_RPM_PER_SECOND = 2702;
    // Smooths the error rate for kD, since the 28 tick encoder is noisy. 1 is no smoothing.
    public static double FLYWHEEL_D_FILTER = 0.3;
    // Skips a motor write when the power moved less than this, since each Expansion Hub write costs
    // loop time. 0.002 is about 12 RPM of feedforward, well inside FLYWHEEL_RPM_TOLERANCE.
    public static double FLYWHEEL_POWER_DEADBAND = 0.002;
    // Bang-bang + feedforward in place of Motion Magic. Far below the target the wheel gets full
    // power, far above it coasts, and within FLYWHEEL_BANG_BANG_RPM it holds with
    // FLYWHEEL_NEAR_GAINS. Off runs Motion Magic with FLYWHEEL_GAINS, as before.
    public static boolean FLYWHEEL_BANG_BANG = true;
    // How far from the target the wheel switches to feedforward, in RPM. Too small and the wheel
    // overshoots on momentum from full power; too large and the slower feedforward does more of
    // the climb. Starting guess until tested.
    public static double FLYWHEEL_BANG_BANG_RPM = 300;
    // Gains near the target in bang-bang mode: feedforward only, kS and kV from FLYWHEEL_GAINS.
    // Add some kP if it settles outside FLYWHEEL_RPM_TOLERANCE.
    public static SlotConfig FLYWHEEL_NEAR_GAINS = new SlotConfig(
            0,          // kP
            0,          // kI
            0,          // kD
            0.454,      // kS
            0.00216,    // kV
            0);         // kA

    // Intake
    public static final String INTAKE1_NAME = "Intake1";  // Expansion Hub motor 2
    public static final String INTAKE2_NAME = "Intake2";  // Expansion Hub motor 3
    // Both motors share a gearbox, so they must turn it the same way, or they will fight.
    public static final DcMotorSimple.Direction INTAKE1_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction INTAKE2_DIRECTION = DcMotorSimple.Direction.FORWARD;
    public static final DcMotor.ZeroPowerBehavior INTAKE_ZERO_POWER = DcMotor.ZeroPowerBehavior.BRAKE;
    public static double INTAKE_IN_PERCENT = 100;
    public static double INTAKE_OUT_PERCENT = -75;
    public static double INTAKE_SHOOT_PERCENT = 100;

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
    // When the target crosses the blind zone behind the limits, the turret holds at the limit it's at,
    // and only swings the long way round to the other limit once the target is this far past it. Stops
    // it swinging back and forth when the target sits near +-180.
    public static double TURRET_WRAP_HYSTERESIS_DEGREES = 10;
    // How long it holds before swinging anyway, in seconds. A target that stays just past the far limit
    // this long is really there, not noise, and holding would leave the turret off target for good.
    public static double TURRET_WRAP_HOLD_SECONDS = 0.5;

    // Stopper
    public static final String STOPPER_NAME = "Stopper";  // Control Hub servo 1
    public static double STOPPER_OPEN_POSITION = 0.6;
    public static double STOPPER_CLOSED_POSITION = 0.35;

    // Match loader
    public static final String MATCH_LOADER_NAME = "MatchLoader";  // Control Hub servo 3
    public static double MATCH_LOADER_LOAD_POSITION = 0.735;
    public static double MATCH_LOADER_RETRACT_POSITION = 0.05;
}
