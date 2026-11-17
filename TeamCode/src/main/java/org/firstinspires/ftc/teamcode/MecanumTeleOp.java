package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;
import java.util.PriorityQueue;

@TeleOp(name = "Mecanum Drive")
public class MecanumTeleOp extends LinearOpMode {

    private static final double DRIVE_SPEED = 1.0;
    private static final double DRIVE_RAMP_SECONDS = 0.150;
    private static final double TRIGGER_THRESHOLD = 0.1;

    private static final double AIM_GAIN = 0.015;
    private static final double MAX_AIM_POWER = 0.25;
    private static final double AIM_TOLERANCE_DEG = 2.0;
    private static final double AIM_DIRECTION = -1.0;

    // قياسات المعايرة السابقة لمسافة 50 سم.
    private static final double FORWARD_TICKS_TO_INCHES =
            (50.0 / 2.54) / 9889.0;
    private static final double STRAFE_TICKS_TO_INCHES =
            (50.0 / 2.54) / 10119.0;

    private static final double FORWARD_ENCODER_DIRECTION =
            Encoder.FORWARD;
    private static final double STRAFE_ENCODER_DIRECTION =
            Encoder.FORWARD;

    // الأودوميتري بالنسبة لمركز الروبوت.
    private static final double X_POD_OFFSET_INCHES =
            -(47.0 / 2.0 - 7.0) / 2.54;
    private static final double Y_POD_OFFSET_INCHES =
            -(50.0 / 2.0 - 9.0) / 2.54;

    // خريطة الحلبة بالسنتيمتر.
    private static final double FIELD_SIZE_CM = 361.0;

    // مكان مركز الروبوت عند نقطة البداية، مقاسًا من حائطي الزاوية.
    private static final double HOME_X_CM = 40.0;
    private static final double HOME_Y_CM = 40.0;

    // الروبوت يبدأ من تحت اليمين وموجه نحو منتصف الحلبة.
    private static final double START_HEADING_IN_FIELD_DEG = 45.0;

    // أبعاد الروبوت: 47 × 50 سم.
    // نضيف هامشًا حول العوائق حتى نخطط لمسار لمركز الروبوت.
    private static final double ROBOT_CLEARANCE_CM =
            Math.hypot(47.0, 50.0) / 2.0 + 5.0;

    private static final double GRID_STEP_CM = 5.0;
    private static final double WAYPOINT_TOLERANCE_CM = 3.0;
    private static final double HOME_TOLERANCE_CM = 5.0;
    private static final double MIN_RETURN_POWER = 0.10;
    private static final double MAX_RETURN_POWER = 0.80;
    private static final long RETURN_TIMEOUT_NS =
            45_000_000_000L;

    private static final double MAX_RETURN_FORWARD_POWER = 0.80;

    @Override
    public void runOpMode() {
        DcMotor frontLeft =
                hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor frontRight =
                hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor backLeft =
                hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor backRight =
                hardwareMap.get(DcMotor.class, "backRight");

        DcMotor intakeMotor =
                hardwareMap.get(DcMotor.class, "intakeMotor");
        DcMotor shooterMotor =
                hardwareMap.get(DcMotor.class, "shooter");

        CRServo servoPort1 =
                hardwareMap.get(CRServo.class, "intakeServoRight");

        // Expansion Hub: port 2 = odoForward، port 3 = odoStrafe.
        DcMotor forwardPodPort =
                hardwareMap.get(DcMotor.class, "odoForward");
        DcMotor strafePodPort =
                hardwareMap.get(DcMotor.class, "odoStrafe");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        intakeMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        servoPort1.setDirection(DcMotorSimple.Direction.REVERSE);

        forwardPodPort.setPower(0);
        strafePodPort.setPower(0);

        DcMotor[] poweredMotors = {
                frontLeft,
                frontRight,
                backLeft,
                backRight,
                intakeMotor,
                shooterMotor
        };

        for (DcMotor motor : poweredMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(
                    DcMotor.ZeroPowerBehavior.BRAKE
            );
        }

        VisionPortal visionPortal = null;

        try {
            TwoWheelConfig config = new TwoWheelConfig(c -> {
                c.xPodName.set("odoForward");
                c.yPodName.set("odoStrafe");
                c.imuName.set("imu");

                c.forwardTicksToInches.set(
                        FORWARD_TICKS_TO_INCHES
                );
                c.strafeTicksToInches.set(
                        STRAFE_TICKS_TO_INCHES
                );

                c.xPodDirection.set(
                        FORWARD_ENCODER_DIRECTION
                );
                c.yPodDirection.set(
                        STRAFE_ENCODER_DIRECTION
                );

                c.xPodOffset.set(X_POD_OFFSET_INCHES);
                c.yPodOffset.set(Y_POD_OFFSET_INCHES);

                // الشعار يمين الروبوت ومنافذ USB باتجاه قدّامه.
                c.imu.set(new RevHubIMU(
                        new RevHubOrientationOnRobot(
                                RevHubOrientationOnRobot
                                        .LogoFacingDirection.RIGHT,
                                RevHubOrientationOnRobot
                                        .UsbFacingDirection.FORWARD
                        )
                ));
            });

            TwoWheelLocalizer localizer =
                    new TwoWheelLocalizer(hardwareMap, config);

            AStarPlanner planner = new AStarPlanner();

            AprilTagProcessor aprilTag =
                    new AprilTagProcessor.Builder().build();

            visionPortal = new VisionPortal.Builder()
                    .setCamera(
                            hardwareMap.get(
                                    WebcamName.class,
                                    "Webcam 1"
                            )
                    )
                    .setCameraResolution(new Size(1280, 720))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aprilTag)
                    .build();

            telemetry.addLine(
                    "R2: Intake | L2: Shooter | R1: Servo"
            );
            telemetry.addLine(
                    "TRIANGLE: Aim at BLUE | SQUARE: Plan route home"
            );
            telemetry.addLine(
                    "Move a stick to cancel return."
            );
            telemetry.addLine(
                    "Keep robot still when pressing START."
            );
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            // مكان واتجاه الروبوت لحظة START يصبحان نقطة الصفر.
            localizer.reset();
            localizer.setPose(new Pose(0.0, 0.0, 0.0));

            double rampedForward = 0.0;
            double rampedStrafe = 0.0;
            long previousDriveTime = System.nanoTime();

            boolean squarePreviouslyPressed = false;
            boolean returning = false;

            List<FieldPoint> returnPath = Collections.emptyList();
            int nextWaypoint = 0;
            long returnStarted = 0;
            String returnStatus = "Ready";

            while (opModeIsActive()) {
                localizer.update();
                Pose pose = localizer.state().pose();

                double forward = -gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;

                boolean aimHeld = gamepad1.y;
                boolean squarePressed = gamepad1.x;
                boolean squareTapped =
                        squarePressed && !squarePreviouslyPressed;

                squarePreviouslyPressed = squarePressed;

                boolean stickMoved =
                        Math.max(
                                Math.abs(forward),
                                Math.max(
                                        Math.abs(strafe),
                                        Math.abs(turn)
                                )
                        ) > 0.12;

                boolean manualOverride = aimHeld || stickMoved;

                long now = System.nanoTime();
                double dtSeconds =
                        (now - previousDriveTime) / 1_000_000_000.0;
                previousDriveTime = now;

                double maxStep =
                        Math.min(dtSeconds, 0.05)
                                / DRIVE_RAMP_SECONDS;

                FieldPoint currentFieldPosition =
                        robotPoseToField(pose);

                double fieldHeading =
                        Math.toRadians(START_HEADING_IN_FIELD_DEG)
                                + pose.heading();

                AprilTagClusterDetection blueTarget =
                        findBlueTarget(aprilTag);

                VisionPortal.CameraState cameraState =
                        visionPortal.getCameraState();

                String mode = "Manual driving";

                // إلغاء الرجعة عند تحريك عصا القيادة أو ضغط المربع مرة ثانية.
                if (returning && (manualOverride || squareTapped)) {
                    returning = false;
                    returnStatus = "Cancelled";
                }

                // المربع يحسب طريقًا جديدًا من الموقع الحالي إلى البداية.
                if (!returning
                        && squareTapped
                        && !manualOverride) {
                    returnPath = planner.plan(
                            currentFieldPosition,
                            new FieldPoint(HOME_X_CM, HOME_Y_CM)
                    );

                    if (returnPath.isEmpty()) {
                        returnStatus = "No clear route";
                    } else if (returnPath.size() == 1
                            || currentFieldPosition.distanceTo(
                                    new FieldPoint(
                                            HOME_X_CM,
                                            HOME_Y_CM
                                    )
                            ) <= HOME_TOLERANCE_CM) {
                        returnStatus = "Already at START";
                    } else {
                        returning = true;
                        nextWaypoint = 1;
                        returnStarted = now;
                        returnStatus = "A* route planned";
                    }
                }

                if (returning) {
                    mode = "Returning by planned route";

                    rampedForward = 0.0;
                    rampedStrafe = 0.0;
                    forward = 0.0;
                    strafe = 0.0;
                    turn = 0.0;

                    FieldPoint home =
                            new FieldPoint(HOME_X_CM, HOME_Y_CM);

                    double distanceHome =
                            currentFieldPosition.distanceTo(home);

                    if (now - returnStarted > RETURN_TIMEOUT_NS) {
                        returning = false;
                        returnStatus = "Timed out";

                    } else if (distanceHome <= HOME_TOLERANCE_CM) {
                        returning = false;
                        returnStatus = "At START";

                    } else {
                        while (nextWaypoint
                                < returnPath.size() - 1
                                && currentFieldPosition.distanceTo(
                                        returnPath.get(nextWaypoint)
                                ) <= WAYPOINT_TOLERANCE_CM) {
                            nextWaypoint++;
                        }

                        if (nextWaypoint >= returnPath.size()) {
                            returning = false;
                            returnStatus = "At START";
                        } else {
                            FieldPoint target =
                                    returnPath.get(nextWaypoint);

                            double dx =
                                    target.x - currentFieldPosition.x;
                            double dy =
                                    target.y - currentFieldPosition.y;

                            // تحويل اتجاه الطريق من إحداثيات الحلبة
                            // إلى اتجاه الروبوت.
                            double robotForward =
                                    dx * Math.cos(fieldHeading)
                                            + dy * Math.sin(fieldHeading);

                            double robotRight =
                                    dx * Math.sin(fieldHeading)
                                            - dy * Math.cos(fieldHeading);

                            double demand =
                                    Math.abs(robotForward)
                                            + Math.abs(robotRight);

                            if (demand > 0.0001) {
                                double distance =
                                        currentFieldPosition.distanceTo(
                                                target
                                        );

                                double power = Range.clip(
                                        0.015 * distance,
                                        MIN_RETURN_POWER,
                                        MAX_RETURN_FORWARD_POWER
                                );

                                double scale = power / demand;
                                forward = robotForward * scale;
                                strafe = robotRight * scale;
                            }

                            // لا يطلب من الروبوت أن يلف أثناء الرجعة.
                            turn = 0.0;
                        }
                    }

                } else if (aimHeld) {
                    rampedForward = 0.0;
                    rampedStrafe = 0.0;
                    forward = 0.0;
                    strafe = 0.0;
                    turn = 0.0;

                    if (cameraState
                            != VisionPortal.CameraState.STREAMING) {
                        mode = "Camera not streaming";

                    } else if (blueTarget == null) {
                        mode = "BLUE not visible";

                    } else {
                        double bearing =
                                blueTarget.ftcPose.bearing;

                        if (Math.abs(bearing)
                                <= AIM_TOLERANCE_DEG) {
                            mode = "BLUE aligned";
                        } else {
                            turn = Range.clip(
                                    AIM_DIRECTION
                                            * bearing
                                            * AIM_GAIN,
                                    -MAX_AIM_POWER,
                                    MAX_AIM_POWER
                            );
                            mode = "Aiming at BLUE";
                        }
                    }

                } else {
                    rampedForward =
                            rampAxis(
                                    forward,
                                    rampedForward,
                                    maxStep
                            );
                    rampedStrafe =
                            rampAxis(
                                    strafe,
                                    rampedStrafe,
                                    maxStep
                            );

                    forward = rampedForward;
                    strafe = rampedStrafe;
                }

                double denominator = Math.max(
                        Math.abs(forward)
                                + Math.abs(strafe)
                                + Math.abs(turn),
                        1.0
                );

                frontLeft.setPower(
                        (forward + strafe + turn)
                                / denominator * DRIVE_SPEED
                );
                frontRight.setPower(
                        (forward - strafe - turn)
                                / denominator * DRIVE_SPEED
                );
                backLeft.setPower(
                        (forward - strafe + turn)
                                / denominator * DRIVE_SPEED
                );
                backRight.setPower(
                        (forward + strafe - turn)
                                / denominator * DRIVE_SPEED
                );

                // R2 يشغل intakeMotor على Expansion Hub port 0.
                double intakePower =
                        gamepad1.right_trigger > TRIGGER_THRESHOLD
                                ? 1.0
                                : 0.0;

                // L2 يشغل shooter على Expansion Hub port 1.
                double shooterPower =
                        gamepad1.left_trigger > TRIGGER_THRESHOLD
                                ? 1.0
                                : 0.0;

                intakeMotor.setPower(intakePower);
                shooterMotor.setPower(shooterPower);

                // R1 يشغل السيرفو المستمر على Servo port 1.
                double servoPower =
                        gamepad1.right_bumper ? 1.0 : 0.0;
                servoPort1.setPower(servoPower);

                double headingDegrees = Math.toDegrees(
                        Math.atan2(
                                Math.sin(pose.heading()),
                                Math.cos(pose.heading())
                        )
                );

                telemetry.addData(
                        "Robot X from start (cm)",
                        "%.1f",
                        pose.x() * 2.54
                );
                telemetry.addData(
                        "Robot Y from start (cm)",
                        "%.1f",
                        pose.y() * 2.54
                );
                telemetry.addData(
                        "Field X (cm)",
                        "%.1f",
                        currentFieldPosition.x
                );
                telemetry.addData(
                        "Field Y (cm)",
                        "%.1f",
                        currentFieldPosition.y
                );
                telemetry.addData(
                        "Heading from start (deg)",
                        "%.1f",
                        headingDegrees
                );
                telemetry.addData("Mode", mode);
                telemetry.addData("Square return", returnStatus);

                telemetry.addData(
                        "Forward pod ticks",
                        forwardPodPort.getCurrentPosition()
                );
                telemetry.addData(
                        "Strafe pod ticks",
                        strafePodPort.getCurrentPosition()
                );

                telemetry.addData("Camera", cameraState);
                telemetry.addData(
                        "BLUE visible",
                        blueTarget != null
                );

                if (blueTarget != null) {
                    telemetry.addData(
                            "BLUE bearing (deg)",
                            "%.1f",
                            blueTarget.ftcPose.bearing
                    );
                }

                telemetry.addData("Intake power", intakePower);
                telemetry.addData("Shooter power", shooterPower);
                telemetry.addData(
                        "Servo port 1 power (R1)",
                        servoPower
                );
                telemetry.addData(
                        "Planned route points",
                        returnPath.size()
                );

                telemetry.update();
                sleep(20);
            }

        } finally {
            for (DcMotor motor : poweredMotors) {
                motor.setPower(0);
            }

            servoPort1.setPower(0);

            if (visionPortal != null) {
                visionPortal.close();
            }
        }
    }

    /**
     * يحول الموقع المحلي للروبوت إلى إحداثيات الحلبة.
     * إحداثيات الحلبة تبدأ من الزاوية تحت يمين.
     */
    private static FieldPoint robotPoseToField(Pose pose) {
        double robotForwardCm = pose.x() * 2.54;
        double robotLeftCm = pose.y() * 2.54;

        double startHeading =
                Math.toRadians(START_HEADING_IN_FIELD_DEG);

        double fieldX =
                HOME_X_CM
                        + robotForwardCm * Math.cos(startHeading)
                        - robotLeftCm * Math.sin(startHeading);

        double fieldY =
                HOME_Y_CM
                        + robotForwardCm * Math.sin(startHeading)
                        + robotLeftCm * Math.cos(startHeading);

        return new FieldPoint(fieldX, fieldY);
    }

    private static final class FieldPoint {
        final double x;
        final double y;

        FieldPoint(double x, double y) {
            this.x = x;
            this.y = y;
        }

        double distanceTo(FieldPoint other) {
            return Math.hypot(x - other.x, y - other.y);
        }
    }

    /**
     * A* على شبكة 5 سم، مع توسيع العوائق حسب حجم الروبوت.
     */
    private static final class AStarPlanner {
        private static final int GRID_COUNT =
                (int) Math.floor(
                        FIELD_SIZE_CM / GRID_STEP_CM
                ) + 1;

        private static final double OBSTACLE_1_X_MIN = 131.25;
        private static final double OBSTACLE_1_X_MAX = 229.75;
        private static final double OBSTACLE_1_Y_MIN = 118.0;
        private static final double OBSTACLE_1_Y_MAX = 123.0;

        private static final double OBSTACLE_2_X_MIN = 131.25;
        private static final double OBSTACLE_2_X_MAX = 229.75;
        private static final double OBSTACLE_2_Y_MIN = 238.0;
        private static final double OBSTACLE_2_Y_MAX = 243.0;

        List<FieldPoint> plan(
                FieldPoint start,
                FieldPoint goal
        ) {
            if (isPointBlocked(start.x, start.y)
                    || isPointBlocked(goal.x, goal.y)) {
                return Collections.emptyList();
            }

            int startX = toGrid(start.x);
            int startY = toGrid(start.y);
            int goalX = toGrid(goal.x);
            int goalY = toGrid(goal.y);

            if (isGridBlocked(startX, startY)
                    || isGridBlocked(goalX, goalY)) {
                return Collections.emptyList();
            }

            double[][] gScore =
                    new double[GRID_COUNT][GRID_COUNT];
            boolean[][] closed =
                    new boolean[GRID_COUNT][GRID_COUNT];
            int[][] parentX =
                    new int[GRID_COUNT][GRID_COUNT];
            int[][] parentY =
                    new int[GRID_COUNT][GRID_COUNT];

            for (int x = 0; x < GRID_COUNT; x++) {
                Arrays.fill(gScore[x], Double.POSITIVE_INFINITY);
                Arrays.fill(parentX[x], -1);
                Arrays.fill(parentY[x], -1);
            }

            PriorityQueue<GridNode> open =
                    new PriorityQueue<>(
                            Comparator.comparingDouble(
                                    (GridNode node) -> node.f
                            )
                    );

            gScore[startX][startY] = 0.0;
            open.add(new GridNode(
                    startX,
                    startY,
                    0.0,
                    heuristic(startX, startY, goalX, goalY)
            ));

            int[] moveX = {-1, 1, 0, 0, -1, -1, 1, 1};
            int[] moveY = {0, 0, -1, 1, -1, 1, -1, 1};

            boolean found = false;

            while (!open.isEmpty()) {
                GridNode current = open.poll();

                if (closed[current.x][current.y]) {
                    continue;
                }

                closed[current.x][current.y] = true;

                if (current.x == goalX
                        && current.y == goalY) {
                    found = true;
                    break;
                }

                for (int i = 0; i < moveX.length; i++) {
                    int nextX = current.x + moveX[i];
                    int nextY = current.y + moveY[i];

                    if (!insideGrid(nextX, nextY)
                            || isGridBlocked(nextX, nextY)
                            || closed[nextX][nextY]) {
                        continue;
                    }

                    boolean diagonal =
                            moveX[i] != 0 && moveY[i] != 0;

                    if (diagonal
                            && (isGridBlocked(
                                    current.x + moveX[i],
                                    current.y
                            )
                            || isGridBlocked(
                                    current.x,
                                    current.y + moveY[i]
                            ))) {
                        continue;
                    }

                    double stepCost = diagonal
                            ? Math.sqrt(2.0)
                            : 1.0;

                    double candidateG =
                            gScore[current.x][current.y]
                                    + stepCost;

                    if (candidateG
                            < gScore[nextX][nextY]) {
                        gScore[nextX][nextY] = candidateG;
                        parentX[nextX][nextY] = current.x;
                        parentY[nextX][nextY] = current.y;

                        double f = candidateG
                                + heuristic(
                                        nextX,
                                        nextY,
                                        goalX,
                                        goalY
                                );

                        open.add(new GridNode(
                                nextX,
                                nextY,
                                candidateG,
                                f
                        ));
                    }
                }
            }

            if (!found) {
                return Collections.emptyList();
            }

            List<FieldPoint> path = new ArrayList<>();
            int currentX = goalX;
            int currentY = goalY;

            while (true) {
                path.add(new FieldPoint(
                        currentX * GRID_STEP_CM,
                        currentY * GRID_STEP_CM
                ));

                if (currentX == startX
                        && currentY == startY) {
                    break;
                }

                int previousX = parentX[currentX][currentY];
                int previousY = parentY[currentX][currentY];

                if (previousX < 0 || previousY < 0) {
                    return Collections.emptyList();
                }

                currentX = previousX;
                currentY = previousY;
            }

            Collections.reverse(path);

            if (path.size() == 1) {
                if (start.distanceTo(goal)
                        <= HOME_TOLERANCE_CM) {
                    return Collections.singletonList(goal);
                }

                List<FieldPoint> direct =
                        new ArrayList<>();
                direct.add(start);
                direct.add(goal);

                if (isSegmentClear(start, goal)) {
                    return direct;
                }

                return Collections.emptyList();
            }

            path.set(0, start);
            path.set(path.size() - 1, goal);

            return simplify(path);
        }

        private List<FieldPoint> simplify(
                List<FieldPoint> path
        ) {
            if (path.size() <= 2) {
                return path;
            }

            List<FieldPoint> result = new ArrayList<>();
            int anchor = 0;
            result.add(path.get(0));

            while (anchor < path.size() - 1) {
                int chosen = anchor + 1;

                for (int candidate = path.size() - 1;
                     candidate > anchor + 1;
                     candidate--) {
                    if (isSegmentClear(
                            path.get(anchor),
                            path.get(candidate)
                    )) {
                        chosen = candidate;
                        break;
                    }
                }

                result.add(path.get(chosen));
                anchor = chosen;
            }

            return result;
        }

        private boolean isSegmentClear(
                FieldPoint start,
                FieldPoint end
        ) {
            double distance = start.distanceTo(end);
            int steps = Math.max(
                    1,
                    (int) Math.ceil(distance / (GRID_STEP_CM / 2.0))
            );

            for (int i = 0; i <= steps; i++) {
                double t = (double) i / steps;

                double x = start.x + (end.x - start.x) * t;
                double y = start.y + (end.y - start.y) * t;

                if (isPointBlocked(x, y)) {
                    return false;
                }
            }

            return true;
        }

        private boolean isPointBlocked(double x, double y) {
            if (x < ROBOT_CLEARANCE_CM
                    || y < ROBOT_CLEARANCE_CM
                    || x > FIELD_SIZE_CM - ROBOT_CLEARANCE_CM
                    || y > FIELD_SIZE_CM - ROBOT_CLEARANCE_CM) {
                return true;
            }

            return insideInflatedRectangle(
                    x,
                    y,
                    OBSTACLE_1_X_MIN,
                    OBSTACLE_1_X_MAX,
                    OBSTACLE_1_Y_MIN,
                    OBSTACLE_1_Y_MAX
            ) || insideInflatedRectangle(
                    x,
                    y,
                    OBSTACLE_2_X_MIN,
                    OBSTACLE_2_X_MAX,
                    OBSTACLE_2_Y_MIN,
                    OBSTACLE_2_Y_MAX
            );
        }

        private boolean insideInflatedRectangle(
                double x,
                double y,
                double minX,
                double maxX,
                double minY,
                double maxY
        ) {
            return x >= minX - ROBOT_CLEARANCE_CM
                    && x <= maxX + ROBOT_CLEARANCE_CM
                    && y >= minY - ROBOT_CLEARANCE_CM
                    && y <= maxY + ROBOT_CLEARANCE_CM;
        }

        private boolean isGridBlocked(int x, int y) {
            if (!insideGrid(x, y)) {
                return true;
            }

            return isPointBlocked(
                    x * GRID_STEP_CM,
                    y * GRID_STEP_CM
            );
        }

        private boolean insideGrid(int x, int y) {
            return x >= 0
                    && y >= 0
                    && x < GRID_COUNT
                    && y < GRID_COUNT;
        }

        private int toGrid(double coordinateCm) {
            int index = (int) Math.round(
                    coordinateCm / GRID_STEP_CM
            );

            return Math.max(
                    0,
                    Math.min(GRID_COUNT - 1, index)
            );
        }

        private double heuristic(
                int x,
                int y,
                int goalX,
                int goalY
        ) {
            int dx = Math.abs(goalX - x);
            int dy = Math.abs(goalY - y);

            double diagonal =
                    Math.min(dx, dy) * Math.sqrt(2.0);

            double straight =
                    Math.max(dx, dy) - Math.min(dx, dy);

            return diagonal + straight;
        }
    }

    private static final class GridNode {
        final int x;
        final int y;
        final double g;
        final double f;

        GridNode(int x, int y, double g, double f) {
            this.x = x;
            this.y = y;
            this.g = g;
            this.f = f;
        }
    }

    private static AprilTagClusterDetection findBlueTarget(
            AprilTagProcessor aprilTag
    ) {
        AprilTagClusterDetection blueTarget = null;

        for (AprilTagDetection detection
                : aprilTag.getDetections()) {
            if (!(detection
                    instanceof AprilTagClusterDetection)) {
                continue;
            }

            AprilTagClusterDetection cluster =
                    (AprilTagClusterDetection) detection;

            if (cluster.metadata == null
                    || cluster.ftcPose == null) {
                continue;
            }

            String name = cluster.metadata.name;
            double bearing = cluster.ftcPose.bearing;

            if (name == null
                    || !name.toLowerCase(Locale.ROOT)
                            .contains("blue")
                    || Double.isNaN(bearing)
                    || Double.isInfinite(bearing)) {
                continue;
            }

            if (blueTarget == null
                    || Math.abs(bearing)
                    < Math.abs(blueTarget.ftcPose.bearing)) {
                blueTarget = cluster;
            }
        }

        return blueTarget;
    }

    private static double rampAxis(
            double target,
            double current,
            double maxStep
    ) {
        if (Math.abs(target) < 0.05) {
            return 0.0;
        }

        if (target * current < 0.0) {
            current = 0.0;
        }

        if (Math.abs(target) <= Math.abs(current)) {
            return target;
        }

        return current + Math.copySign(
                Math.min(
                        Math.abs(target - current),
                        maxStep
                ),
                target
        );
    }
}
