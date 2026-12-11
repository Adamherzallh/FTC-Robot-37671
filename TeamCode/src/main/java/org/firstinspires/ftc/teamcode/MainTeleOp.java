package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

/** See TeamCode/ROBOT-CODE.md for the control map. */
@TeleOp(name = "Main TeleOp", group = "TeleOp")
public class MainTeleOp extends LinearOpMode {

    /** Rising-edge detector. */
    private static class Edge {
        private boolean prev = false;
        boolean pressed(boolean now) {
            boolean r = now && !prev;
            prev = now;
            return r;
        }
    }

    private final Edge eFieldToggle = new Edge(), eResetHeading = new Edge(), eFlywheel = new Edge(),
            eShootOne = new Edge(), eShootAll = new Edge(), eCancel = new Edge(), eGate = new Edge(),
            ePreset0 = new Edge(), ePreset1 = new Edge(), ePreset2 = new Edge(),
            eRpmUp = new Edge(), eRpmDown = new Edge(), eReady = new Edge();

    @Override
    public void runOpMode() {
        Robot robot = new Robot(hardwareMap);
        Alliance alliance = PoseStorage.alliance;
        boolean fromAuto = PoseStorage.valid;

        while (!isStarted() && !isStopRequested()) {
            if (!fromAuto) {
                if (gamepad1.dpad_left) alliance = Alliance.RED;
                if (gamepad1.dpad_right) alliance = Alliance.BLUE;
            }
            telemetry.addData("Alliance", alliance + (fromAuto ? " (from Auto)" : " (D-pad L=red, R=blue)"));
            telemetry.addData("Start pose", fromAuto ? PoseStorage.pose : startPose(alliance, 0));
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        robot.localizer.setPose(fromAuto ? PoseStorage.pose : startPose(alliance, 0));
        PoseStorage.valid = false;

        final double fwdHeading = driverForwardHeading(alliance);
        double fcOffset = 0; // set by "reset heading"
        boolean fieldCentric = false;
        boolean wasReady = false;
        ElapsedTime loopTimer = new ElapsedTime();
        double lastT = 0;

        try {
            while (opModeIsActive()) {
                robot.update();
                double now = loopTimer.seconds();
                double dt = now - lastT;
                lastT = now;
                Gamepad g1 = gamepad1, g2 = gamepad2;
                Pose pose = robot.localizer.getPose();

                // ------------------------------------------------ drive (gamepad1)
                if (eFieldToggle.pressed(g1.a)) fieldCentric = !fieldCentric;
                if (eResetHeading.pressed(g1.b)) fcOffset = Pose.wrap(pose.h - fwdHeading);

                double fwd = db(-g1.left_stick_y);
                double left = db(-g1.left_stick_x);
                double turn = db(-g1.right_stick_x);
                double scale = g1.left_bumper ? SLOW_MODE_SCALE : 1.0;
                fwd *= scale; left *= scale; turn *= scale;
                if (fieldCentric) {
                    double rel = Pose.wrap(pose.h - fwdHeading - fcOffset);
                    robot.hw.driveFieldCentric(fwd, left, turn, rel);
                } else {
                    robot.hw.driveRobot(fwd, left, turn);
                }

                // ------------------------------------------------ shooter (gamepad2 or gamepad1)
                Shooter sh = robot.shooter;
                if (eFlywheel.pressed(g2.a || g1.x)) sh.setSpinning(!sh.isSpinning());
                if (ePreset0.pressed(g2.dpad_left || g1.dpad_left)) sh.setPreset(0);
                if (ePreset1.pressed(g2.dpad_down || g1.dpad_down)) sh.setPreset(1);
                if (ePreset2.pressed(g2.dpad_right || g1.dpad_right)) sh.setPreset(2);
                if (eRpmUp.pressed(g2.right_bumper)) sh.trimRpm(RPM_TRIM_STEP);
                if (eRpmDown.pressed(g2.left_bumper)) sh.trimRpm(-RPM_TRIM_STEP);
                double hoodStick = db(-g2.left_stick_y);
                if (hoodStick != 0) sh.trimHood(hoodStick * HOOD_TRIM_RATE_PER_S * Math.min(dt, 0.1));

                if (eShootOne.pressed(g2.x || g1.right_bumper)) sh.startShot(1, false);
                if (eShootAll.pressed(g2.y || g1.y)) sh.startShot(TELEOP_SHOOT_ALL_COUNT, false);
                if (eCancel.pressed(g2.b || g1.back || g2.dpad_up)) sh.cancel();

                // ------------------------------------------------ intake (either gamepad); the shot sequence owns feeders while busy
                double in = Math.max(g1.right_trigger, g2.right_trigger);
                double rev = Math.max(g1.left_trigger, g2.left_trigger);
                boolean feedersActive = false;
                if (!sh.isBusy()) {
                    if (in > 0.05) {
                        robot.hw.setIntakePower(in * INTAKE_POWER);
                        robot.hw.setTransferPower(INTAKE_RUNS_TRANSFER ? TRANSFER_LOAD_POWER : 0);
                        feedersActive = true;
                    } else if (rev > 0.05) {
                        robot.hw.setIntakePower(-rev * INTAKE_POWER);
                        robot.hw.setTransferPower(INTAKE_RUNS_TRANSFER ? -TRANSFER_LOAD_POWER : 0);
                        feedersActive = true;
                    } else {
                        robot.hw.stopFeeders();
                    }
                    // manual gate (g2 start). Only close it when the Transfer is stopped.
                    if (eGate.pressed(g2.start) && (!sh.isGateOpen()
                            || (!feedersActive && robot.hw.secondsSinceFeedersOn() >= TRANSFER_STOP_S))) {
                        sh.setGateOpen(!sh.isGateOpen());
                    }
                }

                // ------------------------------------------------ rumble when flywheel reaches speed
                boolean ready = sh.isReady();
                if (eReady.pressed(ready && !wasReady)) {
                    g1.rumble(250);
                    g2.rumble(250);
                }
                wasReady = ready;

                // ------------------------------------------------ telemetry
                telemetry.addData("Pose", pose);
                telemetry.addData("Drive", fieldCentric ? "FIELD-CENTRIC" : "robot-centric");
                telemetry.addData("Flywheel", "%s  %.0f / %.0f rpm  %s", sh.isSpinning() ? "ON" : "off",
                        sh.getRpm(), sh.getTargetRpm(), ready ? "READY" : "-");
                telemetry.addData("Preset / hood", PRESET_NAMES[sh.getPreset()] + " / %.3f", sh.getHood());
                telemetry.addData("Gate", sh.isGateOpen() ? "OPEN" : "closed");
                telemetry.addData("Shot", sh.getState() + " " + sh.getBallsFed() + "/" + sh.getBallsToShoot());
                telemetry.addData("Transfer A", "%.1f%s", robot.hw.getTransferCurrentA(),
                        robot.hw.isTransferCut() ? "  CUT (overcurrent)" : "");
                telemetry.update();
            }
        } finally {
            PoseStorage.save(robot.localizer.getPose(), alliance);
            PoseStorage.valid = false;
            robot.stopAll();
        }
    }

    private static double db(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }
}
