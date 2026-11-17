package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/** AUTO: يرمي الكرات المحمّلة ثم يصفّ. يسوق بنفس طريقة رجعة SQUARE (A* + الأودوميتري). */
@Autonomous(name = "Mecanum Auto", preselectTeleOp = "Mecanum Drive")
public class MecanumAuto extends LinearOpMode {

    // MEASURE: نقاط بالسنتيمتر بنفس خريطة الـ TeleOp (البداية (40, 40) باتجاه 45° نحو الـ HIVE).
    // قيم مبدئية قريبة من البداية: الروبوت يوصل وهو مواجه اتجاه البداية، ومن نقاط على القطر هذا يواجه الـ HIVE.
    private static final Robot.FieldPoint SHOOT_SPOT = new Robot.FieldPoint(80.0, 80.0); // 57 سم قدام البداية
    private static final Robot.FieldPoint PARK_SPOT = new Robot.FieldPoint(40.0, 120.0);
    private static final double SHOOTER_RPM = 2400.0;
    private static final double AIM_SECONDS = 2.0;  // أقصى وقت للتوسيط على BLUE
    private static final double FEED_SECONDS = 4.0; // R1 + L2 يشتغلون بس والشوتر READY

    @Override
    public void runOpMode() {
        Robot robot = null;
        boolean started = false;

        try {
            robot = new Robot(hardwareMap);

            telemetry.addLine("AUTO: shoot preloads, then park.\n"
                    + "Robot at START, facing the HIVE, still when pressing START.");
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }
            started = true;

            robot.localizer.reset();

            // يرمي بس لو وصل نقطة الرمي وتوسّط على BLUE؛ غير كذا مكانه أو اتجاهه مو مضمون، فيروح يصفّ.
            String shot;
            if (!driveTo(robot, SHOOT_SPOT, true, "Drive to shoot spot")) {
                shot = "Skipped shooting: didn't reach shoot spot";
            } else if (!aim(robot)) {
                shot = "Skipped shooting: BLUE not aligned";
            } else {
                shot = shoot(robot) ? "Fed preloads" : "Shooter never READY: nothing fed";
            }
            robot.runShooter(false, SHOOTER_RPM);
            String park = driveTo(robot, PARK_SPOT, false, "Park") ? "parked" : "NOT parked";

            while (opModeIsActive()) {
                robot.update();
                show(robot, "Done", shot + ", " + park);
            }

        } finally {
            if (robot != null) {
                if (started) {
                    Robot.saveAutoEndPose(robot.pose);
                }
                robot.stop();
            }
        }
    }

    /** يمشي لنقطة بطريق A*؛ الشوتر يدور في الطريق لو shooterOn. يرجع true لو وصل. */
    private boolean driveTo(Robot robot, Robot.FieldPoint goal, boolean shooterOn, String step) {
        robot.update();
        Robot.Route route = new Robot.Route(robot.position, robot.headingOffset, goal, System.nanoTime());

        while (opModeIsActive() && route.active) {
            robot.update();
            route.update(robot.position, robot.headingOffset, robot.fieldHeading(), System.nanoTime());
            robot.drive(route.forward, route.strafe, route.turn, 1.0);
            robot.runShooter(shooterOn, SHOOTER_RPM);
            show(robot, step, route.status);
        }

        robot.drive(0.0, 0.0, 0.0, 1.0);
        show(robot, step, route.status);
        return route.arrived;
    }

    /** يلف لين BLUE في النص (true) أو يخلص AIM_SECONDS (false). */
    private boolean aim(Robot robot) {
        ElapsedTime timer = new ElapsedTime();
        boolean aligned = false;

        while (opModeIsActive() && !aligned && timer.seconds() < AIM_SECONDS) {
            robot.update();
            AprilTagClusterDetection target = robot.findBlueTarget();
            double turn = Robot.aimTurn(target);
            aligned = target != null && turn == 0.0;
            robot.drive(0.0, 0.0, turn, 1.0);
            robot.runShooter(true, SHOOTER_RPM);
            show(robot, "Aim", target == null ? "BLUE not visible" : aligned ? "BLUE aligned" : "Aiming at BLUE");
        }

        robot.drive(0.0, 0.0, 0.0, 1.0);
        return aligned;
    }

    /** يغذي بـ R1 + L2 مع بعض لمدة FEED_SECONDS، بس والشوتر READY (يوقف بين الكرات لين ترجع السرعة). يرجع true لو غذّى. */
    private boolean shoot(Robot robot) {
        ElapsedTime timer = new ElapsedTime();
        boolean fed = false;

        while (opModeIsActive() && timer.seconds() < FEED_SECONDS) {
            robot.update();
            robot.runShooter(true, SHOOTER_RPM);
            fed |= robot.shooterReady;
            double feedPower = robot.shooterReady ? 1.0 : 0.0;
            robot.intakeMotor.setPower(feedPower);
            robot.servoPort1.setPower(feedPower);
            show(robot, "Shoot", robot.shooterReady ? "Feeding" : "Waiting for shooter speed");
        }

        robot.intakeMotor.setPower(0.0);
        robot.servoPort1.setPower(0.0);
        return fed;
    }

    private void show(Robot robot, String step, String status) {
        telemetry.addData("Step", step);
        telemetry.addData("Status", status);
        telemetry.addData("Field X / Y (cm)", "%.1f / %.1f", robot.position.x, robot.position.y);
        telemetry.addData("Heading from start (deg)", "%.1f", Math.toDegrees(robot.headingOffset));
        telemetry.addData("Shooter RPM", "%.0f%s", robot.shooterRpm, robot.shooterReady ? " READY" : "");
        telemetry.update();
    }
}
