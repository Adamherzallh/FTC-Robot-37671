package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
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

    private static final double CM_PER_INCH = 2.54;

    private static final double DRIVE_SPEED = 1.0;
    private static final double DRIVE_RAMP_SECONDS = 0.150;
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double STICK_OVERRIDE = 0.12;

    // goBILDA 6000 RPM (1:1) = 28 عدّة لكل لفة. عجلة 95 مم صلبة، ضغط ~5 مم.
    private static final double SHOOTER_TICKS_PER_REV = 28.0;
    private static final double SHOOTER_START_RPM = 2400.0;
    private static final double SHOOTER_RPM_STEP = 100.0;
    private static final double SHOOTER_MIN_RPM = 1000.0;
    private static final double SHOOTER_MAX_RPM = 3000.0;

    private static final double AIM_GAIN = 0.015;
    private static final double MAX_AIM_POWER = 0.25;
    private static final double AIM_TOLERANCE_DEG = 2.0;
    private static final double AIM_DIRECTION = -1.0;

    // قياسات المعايرة السابقة لمسافة 50 سم.
    private static final double FORWARD_TICKS_TO_INCHES = (50.0 / CM_PER_INCH) / 9889.0;
    private static final double STRAFE_TICKS_TO_INCHES = (50.0 / CM_PER_INCH) / 10119.0;

    // الأودوميتري بالنسبة لمركز الروبوت. الإشارات غير مؤكدة: تحقق منها بـ Pedro TwoWheelTuner.
    private static final double X_POD_OFFSET_INCHES = -(47.0 / 2.0 - 7.0) / CM_PER_INCH;
    private static final double Y_POD_OFFSET_INCHES = -(50.0 / 2.0 - 9.0) / CM_PER_INCH;

    // خريطة الحلبة بالسنتيمتر (BIOBUZZ manual 9.2: 144 in من داخل الحيطان).
    private static final double FIELD_SIZE_CM = 365.75;

    // مكان مركز الروبوت عند البداية، واتجاهه نحو منتصف الحلبة.
    private static final FieldPoint HOME = new FieldPoint(40.0, 40.0);
    private static final double START_HEADING_RAD = Math.toRadians(45.0);
    private static final double START_COS = Math.cos(START_HEADING_RAD);
    private static final double START_SIN = Math.sin(START_HEADING_RAD);

    // نصف قطر الروبوت (47 × 50 سم) + 5 سم هامش، لتخطيط مسار مركزه.
    private static final double ROBOT_CLEARANCE_CM = Math.hypot(47.0, 50.0) / 2.0 + 5.0;

    // العوائق: {minX, maxX, minY, maxY} بالسنتيمتر.
    // HIVE Structure (manual 9.6.1): قاعدة 125.65 × 98.95 سم بنص الحلبة. كتلة كاملة مو رجلين،
    // لأن الـ CELLs معلقة بين الرجلين وارتفاعها عن الأرض غير معروف.
    // shortcut: الطول 125.65 على Y (بين حيطة الأحمر والأزرق)؛ لو محور X عندكم هو أحمر→أزرق بدّل X و Y.
    private static final double[][] OBSTACLES = {
            {133.40, 232.35, 120.05, 245.70},
    };

    private static final double GRID_STEP_CM = 5.0;
    // أبعد قفزة نقبلها من نقطة داخل الهامش إلى أقرب خلية آمنة (من روبوت لاصق بالحيطة ≈ 5-20 سم).
    private static final double MAX_SNAP_CM = 40.0;
    private static final double WAYPOINT_TOLERANCE_CM = 3.0;
    private static final double HOME_TOLERANCE_CM = 5.0;
    private static final double RETURN_GAIN = 0.015;
    private static final double MIN_RETURN_POWER = 0.10;
    private static final double MAX_RETURN_POWER = 0.80;
    // نوقف الرجعة إذا ما قرب من هدفه 2 سم خلال ثانية (صدم شي)، أو بعد 5 ث + طول الطريق بسرعة 30 سم/ث (G412/G421).
    private static final long STALL_CHECK_NS = 1_000_000_000L;
    private static final double STALL_MIN_PROGRESS_CM = 2.0;
    private static final long RETURN_TIMEOUT_BASE_NS = 5_000_000_000L;
    private static final double RETURN_MIN_SPEED_CM_PER_S = 30.0;

    @Override
    public void runOpMode() {
        DcMotor frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        DcMotor frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        DcMotor backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        DcMotor backRight = hardwareMap.get(DcMotor.class, "backRight");
        DcMotor intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor"); // Expansion Hub port 0
        DcMotorEx shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter"); // Expansion Hub port 1 + encoder 1
        CRServo servoPort1 = hardwareMap.get(CRServo.class, "intakeServoRight");

        // Expansion Hub: port 2 = odoForward، port 3 = odoStrafe. للقراءة فقط (معايرة).
        DcMotor forwardPodPort = hardwareMap.get(DcMotor.class, "odoForward");
        DcMotor strafePodPort = hardwareMap.get(DcMotor.class, "odoStrafe");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        servoPort1.setDirection(DcMotorSimple.Direction.REVERSE);

        DcMotor[] poweredMotors = {frontLeft, frontRight, backLeft, backRight, intakeMotor, shooterMotor};

        // المود والفرامل تبقى من الأوبمود السابق، فنضبطها صراحة.
        for (DcMotor motor : poweredMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // الفلاي ويل يكمل يدور لوحده لما نترك R2 بدل ما يوقف فجأة.
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // كل قراءات الإنكودر تجي من قراءة مجمّعة وحدة لكل هب بدل رحلة لكل قراءة (لوب أسرع = أودوميتري أدق).
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        VisionPortal visionPortal = null;

        try {
            TwoWheelConfig config = new TwoWheelConfig(c -> {
                c.xPodName.set("odoForward");
                c.yPodName.set("odoStrafe");
                c.imuName.set("imu");
                c.forwardTicksToInches.set(FORWARD_TICKS_TO_INCHES);
                c.strafeTicksToInches.set(STRAFE_TICKS_TO_INCHES);
                c.xPodDirection.set(Encoder.FORWARD);
                c.yPodDirection.set(Encoder.FORWARD);
                c.xPodOffset.set(X_POD_OFFSET_INCHES);
                c.yPodOffset.set(Y_POD_OFFSET_INCHES);
                // الشعار يمين الروبوت ومنافذ USB باتجاه قدّامه.
                c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            });

            TwoWheelLocalizer localizer = new TwoWheelLocalizer(hardwareMap, config);

            AprilTagProcessor aprilTag = new AprilTagProcessor.Builder().build();

            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .setCameraResolution(new Size(1280, 720))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aprilTag)
                    .build();

            telemetry.addLine("R2: Shooter | L2: Intake | R1: Servo | D-pad UP/DOWN: Shooter RPM\n"
                    + "TRIANGLE: Aim at BLUE | SQUARE: Plan route home\n"
                    + "Move a stick or press SQUARE to cancel return.\n"
                    + "Keep robot still when pressing START.");
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            // مكان واتجاه الروبوت لحظة START يصبحان نقطة الصفر (يصفر الـ IMU والإنكودرات والوضع).
            localizer.reset();

            double rampedForward = 0.0;
            double rampedStrafe = 0.0;
            long previousDriveTime = System.nanoTime();

            boolean returning = false;

            double shooterTargetRpm = SHOOTER_START_RPM;
            boolean shooterVelocityMode = false;

            List<FieldPoint> returnPath = Collections.emptyList();
            int nextWaypoint = 0;
            long returnStarted = 0;
            long returnTimeoutNs = 0;
            long stallCheckTime = 0;
            double stallCheckDistance = 0.0;
            int stallWaypoint = -1;
            String returnStatus = "Ready";

            while (opModeIsActive()) {
                localizer.update();
                Pose pose = localizer.state().pose();

                double forward = -gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;

                boolean aimHeld = gamepad1.y;
                boolean squareTapped = gamepad1.xWasPressed();  // SQUARE

                boolean manualOverride = aimHeld
                        || Math.abs(forward) > STICK_OVERRIDE
                        || Math.abs(strafe) > STICK_OVERRIDE
                        || Math.abs(turn) > STICK_OVERRIDE;

                long now = System.nanoTime();
                double maxStep = Math.min((now - previousDriveTime) / 1e9, 0.05) / DRIVE_RAMP_SECONDS;
                previousDriveTime = now;

                FieldPoint position = robotPoseToField(pose);
                double fieldHeading = START_HEADING_RAD + pose.heading();

                AprilTagClusterDetection blueTarget = findBlueTarget(aprilTag);
                VisionPortal.CameraState cameraState = visionPortal.getCameraState();

                String mode = "Manual driving";

                // أثناء الرجعة: العصا أو المربع يلغيها. غير ذلك: المربع يخطط طريقًا إلى البداية.
                if (returning && (manualOverride || squareTapped)) {
                    returning = false;
                    returnStatus = "Cancelled";
                } else if (squareTapped && !manualOverride) {
                    if (position.distanceTo(HOME) <= HOME_TOLERANCE_CM) {
                        returnStatus = "Already at START";
                    } else {
                        returnPath = AStarPlanner.plan(position, HOME);
                        if (returnPath.isEmpty()) {
                            returnStatus = "No clear route: check Field X/Y (odometry)";
                        } else {
                            returning = true;
                            nextWaypoint = 1;
                            returnStarted = now;
                            returnTimeoutNs = RETURN_TIMEOUT_BASE_NS
                                    + (long) (pathLength(returnPath) / RETURN_MIN_SPEED_CM_PER_S * 1e9);
                            stallWaypoint = -1;
                            returnStatus = "A* route planned";
                        }
                    }
                }

                if (returning || aimHeld) {
                    rampedForward = rampedStrafe = 0.0;
                    forward = strafe = turn = 0.0;
                }

                if (returning) {
                    mode = "Returning by planned route";

                    if (now - returnStarted > returnTimeoutNs) {
                        returning = false;
                        returnStatus = "Timed out";
                    } else if (position.distanceTo(HOME) <= HOME_TOLERANCE_CM) {
                        returning = false;
                        returnStatus = "At START";
                    } else {
                        while (nextWaypoint < returnPath.size() - 1
                                && position.distanceTo(returnPath.get(nextWaypoint)) <= WAYPOINT_TOLERANCE_CM) {
                            nextWaypoint++;
                        }

                        FieldPoint target = returnPath.get(nextWaypoint);
                        double targetDistance = position.distanceTo(target);

                        // التقدم = كم قربنا من الهدف الحالي، مو كم تحركنا (الدوران أو الانزلاق على حيطة ما يُحسب).
                        if (nextWaypoint != stallWaypoint) {
                            stallWaypoint = nextWaypoint;
                            stallCheckTime = now;
                            stallCheckDistance = targetDistance;
                        } else if (now - stallCheckTime > STALL_CHECK_NS) {
                            if (stallCheckDistance - targetDistance < STALL_MIN_PROGRESS_CM) {
                                returning = false;
                                returnStatus = "Stopped: no progress (blocked?)";
                            }
                            stallCheckTime = now;
                            stallCheckDistance = targetDistance;
                        }

                        double dx = target.x - position.x;
                        double dy = target.y - position.y;

                        // تحويل اتجاه الطريق من إحداثيات الحلبة إلى اتجاه الروبوت. بدون لف.
                        double robotForward = dx * Math.cos(fieldHeading) + dy * Math.sin(fieldHeading);
                        double robotRight = dx * Math.sin(fieldHeading) - dy * Math.cos(fieldHeading);
                        double demand = Math.abs(robotForward) + Math.abs(robotRight);

                        if (returning && demand > 0.0001) {
                            double power = Range.clip(RETURN_GAIN * targetDistance,
                                    MIN_RETURN_POWER, MAX_RETURN_POWER);
                            forward = robotForward * power / demand;
                            strafe = robotRight * power / demand;
                        }
                    }

                } else if (aimHeld) {
                    if (cameraState != VisionPortal.CameraState.STREAMING) {
                        mode = "Camera not streaming";
                    } else if (blueTarget == null) {
                        mode = "BLUE not visible";
                    } else if (Math.abs(blueTarget.ftcPose.bearing) <= AIM_TOLERANCE_DEG) {
                        mode = "BLUE aligned";
                    } else {
                        turn = Range.clip(AIM_DIRECTION * blueTarget.ftcPose.bearing * AIM_GAIN,
                                -MAX_AIM_POWER, MAX_AIM_POWER);
                        mode = "Aiming at BLUE";
                    }

                } else {
                    forward = rampedForward = rampAxis(forward, rampedForward, maxStep);
                    strafe = rampedStrafe = rampAxis(strafe, rampedStrafe, maxStep);
                }

                double scale = DRIVE_SPEED
                        / Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);
                frontLeft.setPower((forward + strafe + turn) * scale);
                frontRight.setPower((forward - strafe - turn) * scale);
                backLeft.setPower((forward - strafe + turn) * scale);
                backRight.setPower((forward + strafe - turn) * scale);

                double intakePower = gamepad1.left_trigger > TRIGGER_THRESHOLD ? 1.0 : 0.0;   // L2
                double servoPower = gamepad1.right_bumper ? 1.0 : 0.0;                          // R1
                intakeMotor.setPower(intakePower);
                servoPort1.setPower(servoPower);

                if (gamepad1.dpadUpWasPressed()) {
                    shooterTargetRpm += SHOOTER_RPM_STEP;
                }
                if (gamepad1.dpadDownWasPressed()) {
                    shooterTargetRpm -= SHOOTER_RPM_STEP;
                }
                shooterTargetRpm = Range.clip(shooterTargetRpm, SHOOTER_MIN_RPM, SHOOTER_MAX_RPM);

                boolean shooterOn = gamepad1.right_trigger > TRIGGER_THRESHOLD;  // R2
                // مود السرعة بهدف صفر يفرمل بقوة، فنرجع لمود القوة عشان العجلة تكمل لوحدها.
                if (shooterOn != shooterVelocityMode) {
                    shooterMotor.setMode(shooterOn
                            ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                    shooterVelocityMode = shooterOn;
                }
                if (shooterOn) {
                    shooterMotor.setVelocity(shooterTargetRpm * SHOOTER_TICKS_PER_REV / 60.0);
                } else {
                    shooterMotor.setPower(0);
                }
                double shooterRpm = shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;

                telemetry.addData("Robot X from start (cm)", "%.1f", pose.x() * CM_PER_INCH);
                telemetry.addData("Robot Y from start (cm)", "%.1f", pose.y() * CM_PER_INCH);
                telemetry.addData("Field X (cm)", "%.1f", position.x);
                telemetry.addData("Field Y (cm)", "%.1f", position.y);
                telemetry.addData("Heading from start (deg)", "%.1f",
                        Math.toDegrees(AngleUnit.normalizeRadians(pose.heading())));
                telemetry.addData("Mode", mode);
                telemetry.addData("Square return", returnStatus);
                telemetry.addData("Forward pod ticks", forwardPodPort.getCurrentPosition());
                telemetry.addData("Strafe pod ticks", strafePodPort.getCurrentPosition());
                telemetry.addData("Camera", cameraState);
                telemetry.addData("BLUE visible", blueTarget != null);
                if (blueTarget != null) {
                    telemetry.addData("BLUE target", blueTarget.metadata.name);
                    telemetry.addData("BLUE bearing (deg)", "%.1f", blueTarget.ftcPose.bearing);
                }
                telemetry.addData("Intake power", intakePower);
                telemetry.addData("Shooter target RPM", "%.0f", shooterTargetRpm);
                telemetry.addData("Shooter actual RPM", "%.0f", shooterRpm);
                telemetry.addData("Shooter", shooterOn ? "ON (R2)" : "off");
                telemetry.addData("Servo port 1 power (R1)", servoPower);
                telemetry.addData("Planned route points", returning ? returnPath.size() : 0);
                telemetry.update();
            }

        } finally {
            // تغيير المود يجبر إرسال قوة 0؛ setPower(0) وحده قد يُتجاهل ويبقى هدف السرعة شغال.
            shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            for (DcMotor motor : poweredMotors) {
                motor.setPower(0);
            }
            servoPort1.setPower(0);
            if (visionPortal != null) {
                visionPortal.close();
            }
        }
    }

    /** يحول الموقع المحلي للروبوت (إنش) إلى إحداثيات الحلبة (سم). */
    private static FieldPoint robotPoseToField(Pose pose) {
        double forwardCm = pose.x() * CM_PER_INCH;
        double leftCm = pose.y() * CM_PER_INCH;
        return new FieldPoint(
                HOME.x + forwardCm * START_COS - leftCm * START_SIN,
                HOME.y + forwardCm * START_SIN + leftCm * START_COS);
    }

    private static double pathLength(List<FieldPoint> path) {
        double length = 0.0;
        for (int i = 1; i < path.size(); i++) {
            length += path.get(i - 1).distanceTo(path.get(i));
        }
        return length;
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

    /** A* على شبكة 5 سم، مع توسيع العوائق حسب حجم الروبوت. */
    private static final class AStarPlanner {
        private static final int GRID_COUNT = (int) (FIELD_SIZE_CM / GRID_STEP_CM) + 1;
        private static final int[] MOVE_X = {-1, 1, 0, 0, -1, -1, 1, 1};
        private static final int[] MOVE_Y = {0, 0, -1, 1, -1, 1, -1, 1};

        static List<FieldPoint> plan(FieldPoint start, FieldPoint goal) {
            // البداية أو الهدف داخل هامش الأمان (لاصق بالحيطة، مثل وضع البداية القانوني G304):
            // نخطط من/إلى أقرب خلية حرة، ونضيف النقطة الحقيقية كقفزة قصيرة على الطرف.
            int[] startCell = nearestFreeCell(start);
            int[] goalCell = nearestFreeCell(goal);
            if (startCell == null || goalCell == null) {
                return Collections.emptyList();
            }
            int startX = startCell[0];
            int startY = startCell[1];
            int goalX = goalCell[0];
            int goalY = goalCell[1];

            double[][] gScore = new double[GRID_COUNT][GRID_COUNT];
            boolean[][] closed = new boolean[GRID_COUNT][GRID_COUNT];
            int[][] parent = new int[GRID_COUNT][GRID_COUNT]; // x * GRID_COUNT + y، و -1 للبداية
            for (int x = 0; x < GRID_COUNT; x++) {
                Arrays.fill(gScore[x], Double.POSITIVE_INFINITY);
                Arrays.fill(parent[x], -1);
            }

            PriorityQueue<GridNode> open =
                    new PriorityQueue<>(Comparator.comparingDouble((GridNode node) -> node.f));
            gScore[startX][startY] = 0.0;
            open.add(new GridNode(startX, startY, heuristic(startX, startY, goalX, goalY)));

            while (!open.isEmpty()) {
                GridNode current = open.poll();
                if (closed[current.x][current.y]) {
                    continue;
                }
                closed[current.x][current.y] = true;

                if (current.x == goalX && current.y == goalY) {
                    return buildPath(parent, goalX, goalY, start, goal,
                            isSnapped(start, startX, startY), isSnapped(goal, goalX, goalY));
                }

                for (int i = 0; i < MOVE_X.length; i++) {
                    int nextX = current.x + MOVE_X[i];
                    int nextY = current.y + MOVE_Y[i];
                    if (isGridBlocked(nextX, nextY) || closed[nextX][nextY]) {
                        continue;
                    }

                    // القطري ممنوع إذا قص زاوية عائق.
                    boolean diagonal = MOVE_X[i] != 0 && MOVE_Y[i] != 0;
                    if (diagonal && (isGridBlocked(nextX, current.y) || isGridBlocked(current.x, nextY))) {
                        continue;
                    }

                    double candidateG = gScore[current.x][current.y] + (diagonal ? Math.sqrt(2.0) : 1.0);
                    if (candidateG < gScore[nextX][nextY]) {
                        gScore[nextX][nextY] = candidateG;
                        parent[nextX][nextY] = current.x * GRID_COUNT + current.y;
                        open.add(new GridNode(nextX, nextY,
                                candidateG + heuristic(nextX, nextY, goalX, goalY)));
                    }
                }
            }

            return Collections.emptyList();
        }

        /** يرجع من الهدف إلى البداية، يضع النقاط الحقيقية على الطرفين، ثم يختصر. */
        private static List<FieldPoint> buildPath(int[][] parent, int goalX, int goalY,
                                                  FieldPoint start, FieldPoint goal,
                                                  boolean startSnapped, boolean goalSnapped) {
            List<FieldPoint> path = new ArrayList<>();
            for (int cell = goalX * GRID_COUNT + goalY; cell >= 0;
                 cell = parent[cell / GRID_COUNT][cell % GRID_COUNT]) {
                path.add(new FieldPoint(cell / GRID_COUNT * GRID_STEP_CM, cell % GRID_COUNT * GRID_STEP_CM));
            }
            Collections.reverse(path);
            if (path.size() == 1) {
                path.add(path.get(0)); // البداية والهدف في نفس الخلية: طرفين نقدر نبدلهم.
            }
            // الطرف المنقول نحتفظ بخليته الحرة ونضيف النقطة الحقيقية؛ غير ذلك النقطة تحل محل الخلية.
            if (startSnapped) {
                path.add(0, start);
            } else {
                path.set(0, start);
            }
            if (goalSnapped) {
                path.add(goal);
            } else {
                path.set(path.size() - 1, goal);
            }
            return simplify(path);
        }

        private static boolean isSnapped(FieldPoint p, int cellX, int cellY) {
            return isPointBlocked(p.x, p.y) || cellX != toGrid(p.x) || cellY != toGrid(p.y);
        }

        /** أقرب خلية حرة لمكان الروبوت، أو null إذا أبعد من MAX_SNAP_CM (غالبًا الأودوميتري غلط). */
        private static int[] nearestFreeCell(FieldPoint p) {
            int centerX = toGrid(p.x);
            int centerY = toGrid(p.y);
            if (!isPointBlocked(p.x, p.y) && !isGridBlocked(centerX, centerY)) {
                return new int[]{centerX, centerY};
            }

            int radius = (int) Math.ceil(MAX_SNAP_CM / GRID_STEP_CM);
            int[] best = null;
            double bestDistance = MAX_SNAP_CM;
            for (int x = centerX - radius; x <= centerX + radius; x++) {
                for (int y = centerY - radius; y <= centerY + radius; y++) {
                    double distance = Math.hypot(x * GRID_STEP_CM - p.x, y * GRID_STEP_CM - p.y);
                    if (distance <= bestDistance && !isGridBlocked(x, y)) {
                        bestDistance = distance;
                        best = new int[]{x, y};
                    }
                }
            }
            return best;
        }

        /** يحذف النقاط التي يمكن تجاوزها بخط مستقيم آمن. */
        private static List<FieldPoint> simplify(List<FieldPoint> path) {
            List<FieldPoint> result = new ArrayList<>();
            result.add(path.get(0));
            int anchor = 0;

            while (anchor < path.size() - 1) {
                int chosen = anchor + 1;
                for (int candidate = path.size() - 1; candidate > anchor + 1; candidate--) {
                    if (isSegmentClear(path.get(anchor), path.get(candidate))) {
                        chosen = candidate;
                        break;
                    }
                }
                result.add(path.get(chosen));
                anchor = chosen;
            }

            return result;
        }

        private static boolean isSegmentClear(FieldPoint start, FieldPoint end) {
            int steps = Math.max(1, (int) Math.ceil(start.distanceTo(end) / (GRID_STEP_CM / 2.0)));
            for (int i = 0; i <= steps; i++) {
                double t = (double) i / steps;
                if (isPointBlocked(start.x + (end.x - start.x) * t, start.y + (end.y - start.y) * t)) {
                    return false;
                }
            }
            return true;
        }

        private static boolean isPointBlocked(double x, double y) {
            double c = ROBOT_CLEARANCE_CM;
            if (x < c || y < c || x > FIELD_SIZE_CM - c || y > FIELD_SIZE_CM - c) {
                return true;
            }
            for (double[] o : OBSTACLES) {
                if (x >= o[0] - c && x <= o[1] + c && y >= o[2] - c && y <= o[3] + c) {
                    return true;
                }
            }
            return false;
        }

        private static boolean isGridBlocked(int x, int y) {
            return x < 0 || y < 0 || x >= GRID_COUNT || y >= GRID_COUNT
                    || isPointBlocked(x * GRID_STEP_CM, y * GRID_STEP_CM);
        }

        private static int toGrid(double coordinateCm) {
            return Range.clip((int) Math.round(coordinateCm / GRID_STEP_CM), 0, GRID_COUNT - 1);
        }

        /** مسافة قطرية (octile) بوحدات الشبكة. */
        private static double heuristic(int x, int y, int goalX, int goalY) {
            int dx = Math.abs(goalX - x);
            int dy = Math.abs(goalY - y);
            return Math.min(dx, dy) * Math.sqrt(2.0) + Math.abs(dx - dy);
        }
    }

    private static final class GridNode {
        final int x;
        final int y;
        final double f;

        GridNode(int x, int y, double f) {
            this.x = x;
            this.y = y;
            this.f = f;
        }
    }

    /** أقرب مجموعة تاغات اسمها فيه "blue" (أصغر زاوية). */
    private static AprilTagClusterDetection findBlueTarget(AprilTagProcessor aprilTag) {
        AprilTagClusterDetection best = null;

        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.ftcPose == null || cluster.metadata.name == null
                    || !cluster.metadata.name.toLowerCase(Locale.ROOT).contains("blue")
                    || !Double.isFinite(cluster.ftcPose.bearing)) {
                continue;
            }
            if (best == null || Math.abs(cluster.ftcPose.bearing) < Math.abs(best.ftcPose.bearing)) {
                best = cluster;
            }
        }

        return best;
    }

    private static double rampAxis(double target, double current, double maxStep) {
        if (Math.abs(target) < 0.05) {
            return 0.0;
        }
        if (target * current < 0.0) {
            current = 0.0;
        }
        if (Math.abs(target) <= Math.abs(current)) {
            return target;
        }
        return current + Math.copySign(Math.min(Math.abs(target - current), maxStep), target);
    }
}
