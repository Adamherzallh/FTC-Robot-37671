package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Every tunable number lives here.
 * Tags: [CAD] = from the CAD/docs, not measured on the real robot.
 *       [PLACEHOLDER] = a guess, tune on the robot/field.
 *       [VERIFY] = sign/direction that must be checked on first power-on.
 * Field units: inches. Angles: radians in code, degrees in names that say DEG.
 */
public final class RobotConstants {
    private RobotConstants() {}

    // ---------------------------------------------------------------- config names [CAD]
    public static final String LF = "left_front_drive";
    public static final String LB = "left_back_drive";
    public static final String RF = "right_front_drive";
    public static final String RB = "right_back_drive";
    public static final String INTAKE = "intake";
    public static final String TRANSFER = "transfer";
    public static final String FLYWHEEL = "flywheel";
    public static final String HOOD_SERVO = "hood_servo";
    public static final String GATE_SERVO = "gate";
    public static final String IMU_NAME = "imu";

    // ---------------------------------------------------------------- drive [VERIFY]
    // Bevel gear pairs make wheel direction vs motor direction non-obvious. Defaults are the usual
    // left=REVERSE / right=FORWARD; see ROBOT-CODE.md test procedure. Fix per motor.
    public static DcMotorSimple.Direction DIR_LF = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction DIR_LB = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction DIR_RF = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction DIR_RB = DcMotorSimple.Direction.FORWARD;
    public static final double SLOW_MODE_SCALE = 0.35;        // [PLACEHOLDER]
    public static final double STICK_DEADBAND = 0.05;         // [PLACEHOLDER]

    // ---------------------------------------------------------------- intake / transfer
    public static DcMotorSimple.Direction DIR_INTAKE = DcMotorSimple.Direction.FORWARD;   // [VERIFY]
    public static DcMotorSimple.Direction DIR_TRANSFER = DcMotorSimple.Direction.FORWARD; // [VERIFY]
    public static final double INTAKE_POWER = 1.0;            // [PLACEHOLDER]
    public static final boolean INTAKE_RUNS_TRANSFER = true;  // [PLACEHOLDER] intake-in also runs the upper Transfer
    public static final double TRANSFER_LOAD_POWER = 0.5;     // [PLACEHOLDER] while loading (gate closed)
    public static final double TRANSFER_FEED_POWER = 1.0;     // [PLACEHOLDER] while shooting
    public static final double INTAKE_FEED_POWER = 1.0;       // [PLACEHOLDER] intake power while shooting
    // Transfer current guard (problem log: ball blocked ahead -> roller can pull a ball down).
    public static final double TRANSFER_CURRENT_LIMIT_A = 4.0;   // [PLACEHOLDER] 5203 stall is ~9.2 A
    public static final double TRANSFER_STALL_TIME_S = 0.25;     // [PLACEHOLDER] over-limit time before cutting
    public static final double TRANSFER_CUTOFF_TIME_S = 0.5;     // [PLACEHOLDER] how long power stays cut
    public static final double CURRENT_POLL_S = 0.05;            // read current at most every 50 ms

    // ---------------------------------------------------------------- flywheel
    public static DcMotorSimple.Direction DIR_FLYWHEEL = DcMotorSimple.Direction.FORWARD; // [VERIFY] ticks must be positive
    public static final double FLYWHEEL_TICKS_PER_REV = 28.0; // [CAD] bare 5203-2402-0001 motor
    public static final double FLYWHEEL_RATIO = 1.0;          // [CAD] 14T/14T chain, flywheel rpm = motor rpm
    public static final boolean USE_CUSTOM_PIDF = true;
    public static double FLYWHEEL_P = 8.0;                    // [PLACEHOLDER]
    public static double FLYWHEEL_I = 0.0;                    // [PLACEHOLDER]
    public static double FLYWHEEL_D = 0.0;                    // [PLACEHOLDER]
    public static double FLYWHEEL_F = 32767.0 / (6000.0 * 28.0 / 60.0); // = 11.7, from free speed [CAD-derived]
    public static final double AT_SPEED_ENTER_RPM = 60;       // [PLACEHOLDER] ready when within this
    public static final double AT_SPEED_EXIT_RPM = 150;       // [PLACEHOLDER] ready lost when beyond this (hysteresis)
    public static final double RPM_TRIM_STEP = 50;            // [PLACEHOLDER]
    public static final double RPM_MAX = 6000;                // [CAD] free speed

    // Presets: index 0 close, 1 mid, 2 far. [PLACEHOLDER] rpm estimate 2400-3400, hood unknown.
    public static final String[] PRESET_NAMES = {"CLOSE", "MID", "FAR"};
    public static final double[] PRESET_RPM = {2400, 2900, 3400};
    public static final double[] PRESET_HOOD = {0.35, 0.50, 0.65};

    // ---------------------------------------------------------------- servos
    // goBILDA 2000-series 300 deg servos use 500-2500 us. [CAD/vendor] Remove if servo behaves oddly.
    public static final double SERVO_PWM_MIN_US = 500;
    public static final double SERVO_PWM_MAX_US = 2500;

    // Hood [PLACEHOLDER]: positions unknown. Keep every preset inside MIN/MAX.
    public static final double HOOD_MIN = 0.20;
    public static final double HOOD_MAX = 0.80;
    public static final double HOOD_TRIM_RATE_PER_S = 0.30;   // TeleOp stick trim speed

    // Gate: closed = 0 deg, open = 34 deg from closed, 300 deg range. [CAD]
    public static final double GATE_CLOSED_POS = 0.15;                     // [VERIFY] keep >= 0.12 so either GATE_OPEN_SIGN stays inside 0..1 (also clamped)
    public static final double GATE_OPEN_SIGN = +1.0;                      // [VERIFY] +1 or -1
    public static final double GATE_OPEN_POS =
            Math.max(0.0, Math.min(1.0, GATE_CLOSED_POS + GATE_OPEN_SIGN * (34.0 / 300.0)));
    public static final double GATE_MOVE_S = 0.25;            // [PLACEHOLDER] time for the finger to move

    // ---------------------------------------------------------------- shot sequence timing [PLACEHOLDER]
    public static final double SPINUP_TIMEOUT_S = 4.0;        // after this, shoot only if rpm >= SHOT_MIN_RPM_FRAC of target, else abort
    public static final double SHOT_MIN_RPM_FRAC = 0.5;       // [PLACEHOLDER] floor to avoid feeding a stalled/backwards wheel
    public static final double FEED_PER_BALL_S = 0.45;        // transfer+intake run time per ball (no ball sensor)
    public static final double RECOVER_MIN_S = 0.12;          // pause between balls
    public static final double RECOVER_TIMEOUT_S = 1.0;       // wait for flywheel to recover
    public static final double RECOVER_ABORT_S = 3.0;         // flywheel never recovers between balls: stop the sequence
    public static final double TRANSFER_STOP_S = 0.15;        // transfer stopped this long before gate closes
    public static final int PRELOAD_COUNT = 4;                // [CAD/rules] G407, 10.3.4
    public static final int TELEOP_SHOOT_ALL_COUNT = 4;       // G407 possession limit

    // ---------------------------------------------------------------- odometry [CAD], signs [VERIFY]
    public static final double POD_TICKS_PER_MM = 19.894;     // [CAD] goBILDA 4-bar pod, 32 mm wheel, 2000 tick/rev
    public static final double FWD_POD_Y_MM = 156.0;          // forward pod, +y = LEFT of robot centre [CAD]
    public static final double SIDE_POD_X_MM = -180.0;        // sideways pod, +x = forward; behind centre = negative [CAD]
    public static final double FWD_POD_SIGN = +1.0;           // [VERIFY] forward travel must increase x
    public static final double SIDE_POD_SIGN = +1.0;          // [VERIFY] strafing LEFT must increase y
    public static final boolean FWD_POD_ON_INTAKE_PORT = true;   // else on the transfer motor's port
    public static final boolean SIDE_POD_ON_INTAKE_PORT = false; // else on the transfer motor's port
    public static final double MM_PER_IN = 25.4;
    public static final double POD_SCALE_FUDGE = 1.0;         // [PLACEHOLDER] tune: commanded vs measured distance

    // ---------------------------------------------------------------- IMU [VERIFY]
    public static final RevHubOrientationOnRobot.LogoFacingDirection IMU_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    public static final RevHubOrientationOnRobot.UsbFacingDirection IMU_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.UP;

    // ---------------------------------------------------------------- autonomous driving [PLACEHOLDER]
    public static final double AUTO_KP_POS = 0.045;           // power per inch of error
    public static final double AUTO_KP_HEADING = 1.4;         // power per radian
    public static final double AUTO_MAX_POWER = 0.6;
    public static final double AUTO_MAX_TURN = 0.5;
    public static final double AUTO_MIN_POWER = 0.10;         // overcome friction
    public static final double AUTO_MIN_TURN = 0.10;
    public static final double AUTO_POS_TOL_IN = 1.5;
    public static final double AUTO_HEADING_TOL_RAD = Math.toRadians(3.0);
    public static final double AUTO_MOVE_TIMEOUT_S = 6.0;
    public static final double AUTO_SHOT_TIMEOUT_S = 12.0;
    public static final int AUTO_PRESET = 1;                  // MID preset used in auto
    public static final boolean AUTO_SHOOT_DEFAULT = false;   // false = LEAVE+PARK only; poses unmeasured, set true after bench-verifying them

    // ---------------------------------------------------------------- field (INFERRED) [PLACEHOLDER]
    // Frame: origin field centre, red wall y=-72, blue wall y=+72, audience x=+72, heading 0 = +x, CCW+.
    // Not stated in the BIOBUZZ manual text; measure on the real field.
    public static final double SHOOTER_YAW_OFFSET_DEG = 180.0; // [VERIFY] shot direction vs robot front, CCW+; shooter v6 fires out the REAR
    // true = blue is red rotated 180 deg (GARDENS in opposite corners hint); false = mirrored across x axis.
    public static final boolean BLUE_IS_ROTATION_OF_RED = true;

    // Red start spots (touching red wall, robot ~18 in, centre 9 in off wall, facing away from wall).
    public static final double START_Y = -63.0;
    public static final double START_HEADING_DEG = 90.0;
    public static final double[] START_X = {40.0, -40.0};     // 0 = audience side, 1 = rear side
    public static final String[] START_NAMES = {"audience-side start", "rear-side start"};
    // Shooting spot: same x as the start, out from the wall.
    public static final double SHOOT_Y = -30.0;
    // Red CELL centres (estimate from 18.8 in spacing). 0 = audience CELL, 1 = rear CELL.
    public static final double[] CELL_X = {9.4, -9.4};
    public static final double CELL_Y = -12.0;
    public static final String[] CELL_NAMES = {"audience CELL", "rear CELL"};
    // Park: partly in LOADING ZONE, off the wall. LZ position along the wall unknown (Fig 9-2).
    public static final double PARK_X = 0.0;                  // [PLACEHOLDER]
    public static final double PARK_Y = -60.0;

    /** Names by physical side: red spot 0 is the audience side; under rotation blue spot 0 is the rear side. */
    public static String startName(Alliance a, int spot) {
        return START_NAMES[(a == Alliance.BLUE && BLUE_IS_ROTATION_OF_RED) ? 1 - spot : spot];
    }

    public static String cellName(Alliance a, int cell) {
        return CELL_NAMES[(a == Alliance.BLUE && BLUE_IS_ROTATION_OF_RED) ? 1 - cell : cell];
    }

    /** Maps a red-side point to the given alliance. */
    public static Pose toAlliance(Pose red, Alliance a) {
        if (a == Alliance.RED) return red;
        if (BLUE_IS_ROTATION_OF_RED) return new Pose(-red.x, -red.y, Pose.wrap(red.h + Math.PI));
        return new Pose(red.x, -red.y, Pose.wrap(-red.h));
    }

    public static Pose startPose(Alliance a, int spot) {
        return toAlliance(new Pose(START_X[spot], START_Y, Math.toRadians(START_HEADING_DEG)), a);
    }

    public static Pose shootPose(Alliance a, int spot, int cell) {
        Pose redSpot = new Pose(START_X[spot], SHOOT_Y, 0);
        double aim = Math.atan2(CELL_Y - SHOOT_Y, CELL_X[cell] - START_X[spot])
                - Math.toRadians(SHOOTER_YAW_OFFSET_DEG);
        return toAlliance(new Pose(redSpot.x, redSpot.y, aim), a);
    }

    public static Pose parkPose(Alliance a) {
        return toAlliance(new Pose(PARK_X, PARK_Y, Math.toRadians(START_HEADING_DEG)), a);
    }

    /** Heading the robot has when the driver's stick-forward means "away from own alliance wall". */
    public static double driverForwardHeading(Alliance a) {
        return a == Alliance.RED ? Math.PI / 2 : -Math.PI / 2;
    }
}
