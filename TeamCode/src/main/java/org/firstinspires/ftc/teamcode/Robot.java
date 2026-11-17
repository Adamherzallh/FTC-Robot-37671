package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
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

/** العتاد والأودوميتري وخريطة الحلبة والقيادة على طريق A*، مشتركة بين MecanumTeleOp و MecanumAuto. */
class Robot {

    static final double CM_PER_INCH = 2.54;

    // goBILDA 6000 RPM (1:1) = 28 عدّة لكل لفة. عجلة 95 مم صلبة، ضغط ~5 مم.
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    // READY يدخل عند ±50 RPM من الهدف ويطلع بعد ±100، عشان ما يرجف عند الحد.
    static final double SHOOTER_READY_RPM = 50.0;

    static final double AIM_GAIN = 0.015;
    static final double MAX_AIM_POWER = 0.25;
    static final double AIM_TOLERANCE_DEG = 2.0;
    static final double AIM_DIRECTION = -1.0;

    // قياسات المعايرة السابقة لمسافة 50 سم.
    static final double FORWARD_TICKS_TO_INCHES = (50.0 / CM_PER_INCH) / 9889.0;
    static final double STRAFE_TICKS_TO_INCHES = (50.0 / CM_PER_INCH) / 10119.0;

    // الأودوميتري بالنسبة لمركز الروبوت. الإشارات غير مؤكدة: تحقق منها بـ Pedro TwoWheelTuner.
    static final double X_POD_OFFSET_INCHES = -(47.0 / 2.0 - 7.0) / CM_PER_INCH;
    static final double Y_POD_OFFSET_INCHES = -(50.0 / 2.0 - 9.0) / CM_PER_INCH;

    // خريطة الحلبة بالسنتيمتر (BIOBUZZ manual 9.2: 144 in من داخل الحيطان).
    static final double FIELD_SIZE_CM = 365.75;

    // مكان مركز الروبوت عند البداية، واتجاهه نحو منتصف الحلبة.
    static final FieldPoint HOME = new FieldPoint(40.0, 40.0);
    static final double START_HEADING_RAD = Math.toRadians(45.0);
    private static final double START_COS = Math.cos(START_HEADING_RAD);
    private static final double START_SIN = Math.sin(START_HEADING_RAD);

    // نصف قطر الروبوت (47 × 50 سم) + 5 سم هامش، لتخطيط مسار مركزه.
    static final double ROBOT_CLEARANCE_CM = Math.hypot(47.0, 50.0) / 2.0 + 5.0;

    // العوائق: {minX, maxX, minY, maxY} بالسنتيمتر.
    // HIVE Structure (manual 9.6.1): قاعدة 125.65 × 98.95 سم بنص الحلبة. كتلة كاملة مو رجلين،
    // لأن الـ CELLs معلقة بين الرجلين وارتفاعها عن الأرض غير معروف.
    // shortcut: الطول 125.65 على Y (بين حيطة الأحمر والأزرق)؛ لو محور X عندكم هو أحمر→أزرق بدّل X و Y.
    static final double[][] OBSTACLES = {
            {133.40, 232.35, 120.05, 245.70},
    };

    static final double GRID_STEP_CM = 5.0;
    // أبعد قفزة نقبلها من نقطة داخل الهامش إلى أقرب خلية آمنة (من روبوت لاصق بالحيطة ≈ 5-20 سم).
    static final double MAX_SNAP_CM = 40.0;
    static final double WAYPOINT_TOLERANCE_CM = 3.0;
    static final double GOAL_TOLERANCE_CM = 5.0;
    static final double RETURN_GAIN = 0.015;
    // MEASURE: أقل قوة تحرك الروبوت بالقطر (F + S في تيليمتري Drive power) + 0.03. الـ 0.10 علّق بالمحاكاة الأقسى.
    static final double MIN_RETURN_POWER = 0.15;
    static final double MAX_RETURN_POWER = 0.80;
    // يرجع لاتجاه البداية (45°) بلف في مكانه: قوة لف لكل راديان. يبدأ لف بنص الطريق لو انحرف أكثر من 10°،
    // وينهي داخل ±3°.
    static final double RETURN_TURN_GAIN = 1.0;
    static final double MIN_RETURN_TURN_POWER = 0.10;
    static final double MAX_RETURN_TURN_POWER = 0.40;
    static final double GOAL_HEADING_TOLERANCE_RAD = Math.toRadians(3.0);
    static final double TURN_START_RAD = Math.toRadians(10.0);
    // نوقف إذا ما قرب من هدفه 2 سم خلال ثانية (صدم شي)، أو ما قرب من الاتجاه 1° خلال ثانية وهو يلف
    // (قوة اللف أقل من الاحتكاك، أو إشارة الـ IMU مقلوبة)، أو بعد 5 ث + الطريق بـ 30 سم/ث + اللف بـ 0.5 راد/ث (G412/G421).
    static final long STALL_CHECK_NS = 1_000_000_000L;
    static final double STALL_MIN_PROGRESS_CM = 2.0;
    static final double STALL_MIN_TURN_RAD = Math.toRadians(1.0);
    static final long RETURN_TIMEOUT_BASE_NS = 5_000_000_000L;
    static final double RETURN_MIN_SPEED_CM_PER_S = 30.0;
    static final double RETURN_MIN_TURN_RAD_PER_S = 0.5;

    // AUTO → TeleOp: آخر مكان للروبوت في AUTO، يُستخدم مرة وحدة لو بدأ الـ TeleOp خلال دقيقة (نفس المباراة).
    private static final long AUTO_HANDOFF_NS = 60_000_000_000L;
    private static Pose autoEndPose;
    private static long autoEndTimeNs;

    final DcMotor frontLeft;
    final DcMotor frontRight;
    final DcMotor backLeft;
    final DcMotor backRight;
    final DcMotor intakeMotor;
    final DcMotorEx shooterMotor;
    final CRServo servoPort1;
    final DcMotor forwardPodPort;
    final DcMotor strafePodPort;
    final TwoWheelLocalizer localizer;
    final AprilTagProcessor aprilTag;
    final VisionPortal visionPortal;
    private final DcMotor[] poweredMotors;

    // تتحدث كل دورة في update().
    Pose pose = new Pose(0.0, 0.0, 0.0);
    FieldPoint position = HOME;
    double headingOffset = 0.0; // كم لف عكس عقارب الساعة من اتجاه البداية، -π..π

    private boolean shooterVelocityMode = false;
    boolean shooterReady = false;
    double shooterRpm = 0.0;

    Robot(HardwareMap hardwareMap) {
        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");
        intakeMotor = hardwareMap.get(DcMotor.class, "intakeMotor"); // Expansion Hub port 0
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter"); // Expansion Hub port 1 + encoder 1
        servoPort1 = hardwareMap.get(CRServo.class, "intakeServoRight");

        // Expansion Hub: port 2 = odoForward، port 3 = odoStrafe. للقراءة فقط (معايرة).
        forwardPodPort = hardwareMap.get(DcMotor.class, "odoForward");
        strafePodPort = hardwareMap.get(DcMotor.class, "odoStrafe");

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);
        servoPort1.setDirection(DcMotorSimple.Direction.REVERSE);

        poweredMotors = new DcMotor[]{frontLeft, frontRight, backLeft, backRight, intakeMotor, shooterMotor};

        // المود والفرامل تبقى من الأوبمود السابق، فنضبطها صراحة.
        for (DcMotor motor : poweredMotors) {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // الفلاي ويل يكمل يدور لوحده لما يطفى بدل ما يوقف فجأة.
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // كل قراءات الإنكودر تجي من قراءة مجمّعة وحدة لكل هب بدل رحلة لكل قراءة (لوب أسرع = أودوميتري أدق).
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        localizer = new TwoWheelLocalizer(hardwareMap, new TwoWheelConfig(c -> {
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
        }));

        aprilTag = new AprilTagProcessor.Builder().build();

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                .setCameraResolution(new Size(1280, 720))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .addProcessor(aprilTag)
                .build();
    }

    /** قراءة أودوميتري جديدة؛ نناديها أول كل دورة. */
    void update() {
        localizer.update();
        pose = localizer.state().pose();
        position = robotPoseToField(pose);
        headingOffset = AngleUnit.normalizeRadians(pose.heading());
    }

    double fieldHeading() {
        return START_HEADING_RAD + pose.heading();
    }

    void drive(double forward, double strafe, double turn, double maxPower) {
        double scale = maxPower / Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);
        frontLeft.setPower((forward + strafe + turn) * scale);
        frontRight.setPower((forward - strafe - turn) * scale);
        backLeft.setPower((forward - strafe + turn) * scale);
        backRight.setPower((forward + strafe - turn) * scale);
    }

    /** يثبت الشوتر على targetRpm بتحكم السرعة في الهب، أو يخليه يكمل لوحده؛ ويحدث shooterRpm و shooterReady. */
    void runShooter(boolean on, double targetRpm) {
        // مود السرعة بهدف صفر يفرمل بقوة، فنرجع لمود القوة عشان العجلة تكمل لوحدها.
        if (on != shooterVelocityMode) {
            shooterMotor.setMode(on ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooterVelocityMode = on;
        }
        if (on) {
            shooterMotor.setVelocity(targetRpm * SHOOTER_TICKS_PER_REV / 60.0);
        } else {
            shooterMotor.setPower(0);
        }
        shooterRpm = shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;
        shooterReady = on && Math.abs(shooterRpm - targetRpm) <= (shooterReady ? 2 : 1) * SHOOTER_READY_RPM;
    }

    void stop() {
        // تغيير المود يجبر إرسال قوة 0؛ setPower(0) وحده قد يُتجاهل ويبقى هدف السرعة شغال.
        shooterMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        for (DcMotor motor : poweredMotors) {
            motor.setPower(0);
        }
        servoPort1.setPower(0);
        visionPortal.close();
    }

    static void saveAutoEndPose(Pose pose) {
        autoEndPose = pose;
        autoEndTimeNs = System.nanoTime();
    }

    static boolean hasAutoEndPose() {
        return autoEndPose != null && System.nanoTime() - autoEndTimeNs < AUTO_HANDOFF_NS;
    }

    /** مكان نهاية AUTO لو لسا صالح، ويمسحه عشان ما ينستخدم مرتين. */
    static Pose takeAutoEndPose() {
        Pose pose = hasAutoEndPose() ? autoEndPose : null;
        autoEndPose = null;
        return pose;
    }

    /** يحول الموقع المحلي للروبوت (إنش) إلى إحداثيات الحلبة (سم). */
    static FieldPoint robotPoseToField(Pose pose) {
        double forwardCm = pose.x() * CM_PER_INCH;
        double leftCm = pose.y() * CM_PER_INCH;
        return new FieldPoint(
                HOME.x + forwardCm * START_COS - leftCm * START_SIN,
                HOME.y + forwardCm * START_SIN + leftCm * START_COS);
    }

    /** أقرب مجموعة تاغات اسمها فيه "blue" (أصغر زاوية). */
    AprilTagClusterDetection findBlueTarget() {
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

    /** قوة اللف لتوسيط BLUE، أو 0 لو مو ظاهر أو متوسط (±AIM_TOLERANCE_DEG). */
    static double aimTurn(AprilTagClusterDetection target) {
        if (target == null || Math.abs(target.ftcPose.bearing) <= AIM_TOLERANCE_DEG) {
            return 0.0;
        }
        return Range.clip(AIM_DIRECTION * target.ftcPose.bearing * AIM_GAIN, -MAX_AIM_POWER, MAX_AIM_POWER);
    }

    private static double pathLength(List<FieldPoint> path) {
        double length = 0.0;
        for (int i = 1; i < path.size(); i++) {
            length += path.get(i - 1).distanceTo(path.get(i));
        }
        return length;
    }

    static final class FieldPoint {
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

    /** يمشي على طريق A* إلى هدف، ويرجع لاتجاه البداية وهو ماشي (رجعة SQUARE و AUTO). */
    static final class Route {
        final FieldPoint goal;
        final List<FieldPoint> path;
        boolean active;
        boolean arrived; // وصل الهدف واتجاهه صح (AUTO يرمي بس لو true)
        String status;
        // قوى هذي الدورة بإطار الروبوت.
        double forward;
        double strafe;
        double turn;

        private final long started;
        private final long timeoutNs;
        private int nextWaypoint = 1;
        private int stallWaypoint = -1;
        private long stallCheckTime;
        private double stallCheckDistance;
        private boolean turning;
        private long turnCheckTime;
        private double turnCheckOffset;

        Route(FieldPoint start, double headingOffset, FieldPoint goal, long now) {
            this.goal = goal;
            started = now;
            if (start.distanceTo(goal) <= GOAL_TOLERANCE_CM
                    && Math.abs(headingOffset) <= GOAL_HEADING_TOLERANCE_RAD) {
                path = Collections.emptyList();
                arrived = true;
                status = "Already there";
            } else {
                path = AStarPlanner.plan(start, goal);
                active = !path.isEmpty();
                status = active ? "A* route planned" : "No clear route: check Field X/Y (odometry)";
            }
            timeoutNs = RETURN_TIMEOUT_BASE_NS + (long) ((pathLength(path) / RETURN_MIN_SPEED_CM_PER_S
                    + Math.abs(headingOffset) / RETURN_MIN_TURN_RAD_PER_S) * 1e9);
        }

        void cancel(String why) {
            active = false;
            status = why;
            forward = strafe = turn = 0.0;
        }

        /** يحسب قوى هذي الدورة؛ يوقف (active = false) عند الوصول أو انتهاء الوقت أو عدم التقدم. */
        void update(FieldPoint position, double headingOffset, double fieldHeading, long now) {
            forward = strafe = turn = 0.0;
            if (!active) {
                return;
            }
            boolean atGoal = position.distanceTo(goal) <= GOAL_TOLERANCE_CM;
            boolean headingDone = Math.abs(headingOffset) <= GOAL_HEADING_TOLERANCE_RAD;
            if (now - started > timeoutNs) {
                cancel("Timed out");
                return;
            }
            if (atGoal && headingDone) {
                cancel("Arrived");
                arrived = true;
                return;
            }

            // يلف في مكانه بس بعيد عن الحيطان والعوائق (كل اتجاه آمن هناك) أو عند الهدف.
            // اللف وهو ماشي يزحلق الروبوت عن الطريق. لف موجب = مع عقارب الساعة، يلغي انحراف عكسها.
            if (!turning && (atGoal || (Math.abs(headingOffset) > TURN_START_RAD
                    && !AStarPlanner.isPointBlocked(position.x, position.y)))) {
                turning = true;
                turnCheckTime = now;
                turnCheckOffset = Math.abs(headingOffset);
            }
            if (turning && headingDone) {
                turning = false;
            }
            if (turning) {
                if (now - turnCheckTime > STALL_CHECK_NS) {
                    if (turnCheckOffset - Math.abs(headingOffset) < STALL_MIN_TURN_RAD) {
                        cancel("Stopped: not turning (turn power too low, or IMU sign)");
                        return;
                    }
                    turnCheckTime = now;
                    turnCheckOffset = Math.abs(headingOffset);
                }
                turn = Math.copySign(Range.clip(RETURN_TURN_GAIN * Math.abs(headingOffset),
                        MIN_RETURN_TURN_POWER, MAX_RETURN_TURN_POWER), headingOffset);
                stallWaypoint = -1; // اللف ما يُحسب توقف بالمشي؛ فحص التقدم يبدأ من جديد بعده
                return;
            }

            while (nextWaypoint < path.size() - 1
                    && position.distanceTo(path.get(nextWaypoint)) <= WAYPOINT_TOLERANCE_CM) {
                nextWaypoint++;
            }

            FieldPoint target = path.get(nextWaypoint);
            double targetDistance = position.distanceTo(target);

            // التقدم = كم قربنا من الهدف الحالي، مو كم تحركنا (الدوران أو الانزلاق على حيطة ما يُحسب).
            if (nextWaypoint != stallWaypoint) {
                stallWaypoint = nextWaypoint;
                stallCheckTime = now;
                stallCheckDistance = targetDistance;
            } else if (now - stallCheckTime > STALL_CHECK_NS) {
                if (stallCheckDistance - targetDistance < STALL_MIN_PROGRESS_CM) {
                    cancel("Stopped: no progress (blocked?)");
                    return;
                }
                stallCheckTime = now;
                stallCheckDistance = targetDistance;
            }

            double dx = target.x - position.x;
            double dy = target.y - position.y;

            // تحويل اتجاه الطريق من إحداثيات الحلبة إلى اتجاه الروبوت.
            double robotForward = dx * Math.cos(fieldHeading) + dy * Math.sin(fieldHeading);
            double robotRight = dx * Math.sin(fieldHeading) - dy * Math.cos(fieldHeading);
            double demand = Math.abs(robotForward) + Math.abs(robotRight);

            if (demand > 0.0001) {
                double power = Range.clip(RETURN_GAIN * targetDistance, MIN_RETURN_POWER, MAX_RETURN_POWER);
                forward = robotForward * power / demand;
                strafe = robotRight * power / demand;
            }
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
}
