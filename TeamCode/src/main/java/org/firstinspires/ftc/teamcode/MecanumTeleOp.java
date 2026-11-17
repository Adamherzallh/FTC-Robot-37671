package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

@TeleOp(name = "Mecanum Drive")
public class MecanumTeleOp extends LinearOpMode {

    private static final double DRIVE_SPEED = 1.0;
    private static final double SLOW_MODE_SCALE = 0.4; // L1
    private static final double DRIVE_RAMP_SECONDS = 0.150;
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double STICK_OVERRIDE = 0.12;

    private static final double SHOOTER_START_RPM = 2400.0;
    private static final double SHOOTER_RPM_STEP = 100.0;
    private static final double SHOOTER_MIN_RPM = 1000.0;
    private static final double SHOOTER_MAX_RPM = 3000.0;

    @Override
    public void runOpMode() {
        Robot robot = null;

        try {
            robot = new Robot(hardwareMap);

            telemetry.addLine("R2: Shooter | L2: Intake | R1: Servo | L1: Slow | D-pad UP/DOWN: Shooter RPM\n"
                    + "TRIANGLE: Aim at BLUE | SQUARE: Plan route home\n"
                    + "Move a stick or press SQUARE to cancel return.\n"
                    + "Keep robot still when pressing START.");
            telemetry.addData("Start pose", Robot.hasAutoEndPose() ? "where AUTO ended" : "START spot");
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }
            gamepad1.xWasPressed(); // ننسى ضغطة SQUARE من وقت INIT عشان ما يبدأ يرجع لحاله

            // مكان واتجاه الروبوت لحظة START يصبحان نقطة الصفر (يصفر الـ IMU والإنكودرات والوضع).
            robot.localizer.reset();
            // بعد AUTO بنفس المباراة نكمل من مكان الروبوت بدل افتراض إنه في البداية.
            Pose autoEndPose = Robot.takeAutoEndPose();
            if (autoEndPose != null) {
                robot.localizer.setPose(autoEndPose);
            }

            double rampedForward = 0.0;
            double rampedStrafe = 0.0;
            long previousDriveTime = System.nanoTime();

            double shooterTargetRpm = SHOOTER_START_RPM;
            Robot.Route route = null;

            while (opModeIsActive()) {
                robot.update();

                double forward = -gamepad1.left_stick_y;
                double strafe = gamepad1.left_stick_x;
                double turn = gamepad1.right_stick_x;

                boolean aimHeld = gamepad1.y;
                boolean squareTapped = gamepad1.xWasPressed(); // SQUARE

                boolean manualOverride = aimHeld
                        || Math.abs(forward) > STICK_OVERRIDE
                        || Math.abs(strafe) > STICK_OVERRIDE
                        || Math.abs(turn) > STICK_OVERRIDE;

                long now = System.nanoTime();
                double maxStep = Math.min((now - previousDriveTime) / 1e9, 0.05) / DRIVE_RAMP_SECONDS;
                previousDriveTime = now;

                AprilTagClusterDetection blueTarget = robot.findBlueTarget();
                VisionPortal.CameraState cameraState = robot.visionPortal.getCameraState();

                String mode = "Manual driving";

                // أثناء الرجعة: العصا أو المربع يلغيها. غير ذلك: المربع يخطط طريقًا إلى البداية.
                if (route != null && route.active && (manualOverride || squareTapped)) {
                    route.cancel("Cancelled");
                } else if (squareTapped && !manualOverride) {
                    route = new Robot.Route(robot.position, robot.headingOffset, Robot.HOME, now);
                }
                boolean returning = route != null && route.active;

                if (returning || aimHeld) {
                    rampedForward = rampedStrafe = 0.0;
                    forward = strafe = turn = 0.0;
                }

                if (returning) {
                    mode = "Returning by planned route";
                    route.update(robot.position, robot.headingOffset, robot.fieldHeading(), now);
                    forward = route.forward;
                    strafe = route.strafe;
                    turn = route.turn;

                } else if (aimHeld) {
                    if (cameraState != VisionPortal.CameraState.STREAMING) {
                        mode = "Camera not streaming";
                    } else if (blueTarget == null) {
                        mode = "BLUE not visible";
                    } else {
                        turn = Robot.aimTurn(blueTarget);
                        mode = turn == 0.0 ? "BLUE aligned" : "Aiming at BLUE";
                    }

                } else {
                    forward = rampedForward = rampAxis(forward, rampedForward, maxStep);
                    strafe = rampedStrafe = rampAxis(strafe, rampedStrafe, maxStep);
                    if (gamepad1.left_bumper) { // L1
                        forward *= SLOW_MODE_SCALE;
                        strafe *= SLOW_MODE_SCALE;
                        turn *= SLOW_MODE_SCALE;
                        mode = "Manual driving (SLOW)";
                    }
                }

                robot.drive(forward, strafe, turn, DRIVE_SPEED);

                double intakePower = gamepad1.left_trigger > TRIGGER_THRESHOLD ? 1.0 : 0.0;   // L2
                double servoPower = gamepad1.right_bumper ? 1.0 : 0.0;                          // R1
                robot.intakeMotor.setPower(intakePower);
                robot.servoPort1.setPower(servoPower);

                if (gamepad1.dpadUpWasPressed()) {
                    shooterTargetRpm += SHOOTER_RPM_STEP;
                }
                if (gamepad1.dpadDownWasPressed()) {
                    shooterTargetRpm -= SHOOTER_RPM_STEP;
                }
                shooterTargetRpm = Range.clip(shooterTargetRpm, SHOOTER_MIN_RPM, SHOOTER_MAX_RPM);

                boolean shooterOn = gamepad1.right_trigger > TRIGGER_THRESHOLD; // R2
                boolean shooterWasReady = robot.shooterReady;
                robot.runShooter(shooterOn, shooterTargetRpm);
                if (robot.shooterReady && !shooterWasReady) {
                    gamepad1.rumble(200); // وصل السرعة (أول مرة وبعد كل كرة): غذّي الحين
                }

                telemetry.addData("Robot X from start (cm)", "%.1f", robot.pose.x() * Robot.CM_PER_INCH);
                telemetry.addData("Robot Y from start (cm)", "%.1f", robot.pose.y() * Robot.CM_PER_INCH);
                telemetry.addData("Field X (cm)", "%.1f", robot.position.x);
                telemetry.addData("Field Y (cm)", "%.1f", robot.position.y);
                telemetry.addData("Heading from start (deg)", "%.1f", Math.toDegrees(robot.headingOffset));
                telemetry.addData("Mode", mode);
                // لقياس أقل قوة تحرك الروبوت (MIN_RETURN_POWER / MIN_RETURN_TURN_POWER): L1 وادفع العصا شوي شوي.
                telemetry.addData("Drive power F/S/T", "%.2f / %.2f / %.2f", forward, strafe, turn);
                telemetry.addData("Square return", route == null ? "Ready" : route.status);
                // shortcut: قراءة البودات مرة ثانية = قراءة مجمّعة زيادة من الـ Expansion Hub كل دورة؛ احذف السطرين بعد فحص الأودوميتري.
                telemetry.addData("Forward pod ticks", robot.forwardPodPort.getCurrentPosition());
                telemetry.addData("Strafe pod ticks", robot.strafePodPort.getCurrentPosition());
                telemetry.addData("Camera", cameraState);
                telemetry.addData("BLUE visible", blueTarget != null);
                if (blueTarget != null) {
                    telemetry.addData("BLUE target", blueTarget.metadata.name);
                    telemetry.addData("BLUE bearing (deg)", "%.1f", blueTarget.ftcPose.bearing);
                }
                telemetry.addData("Intake power", intakePower);
                telemetry.addData("Shooter target RPM", "%.0f", shooterTargetRpm);
                telemetry.addData("Shooter actual RPM", "%.0f", robot.shooterRpm);
                telemetry.addData("Shooter", !shooterOn ? "off" : robot.shooterReady ? "READY" : "spinning up");
                telemetry.addData("Servo port 1 power (R1)", servoPower);
                telemetry.addData("Planned route points", returning ? route.path.size() : 0);
                telemetry.update();
            }

        } finally {
            if (robot != null) {
                robot.stop();
            }
        }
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
