package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Shared autonomous. INIT selection (gamepad1):
 *   D-pad left/right = start spot, D-pad up = target CELL, A = shoot preloads / park only.
 * Plan: spin up while driving to the shooting spot, shoot the preloads, then LEAVE + PARK.
 */
public abstract class AutoBase extends LinearOpMode {
    protected Robot robot;

    protected abstract Alliance alliance();

    private int startSpot = 0;
    private int cell = 0;
    private boolean shoot = AUTO_SHOOT_DEFAULT;

    @Override
    public void runOpMode() {
        Alliance a = alliance();
        robot = new Robot(hardwareMap);
        boolean pL = false, pR = false, pU = false, pA = false;

        while (!isStarted() && !isStopRequested()) {
            boolean l = gamepad1.dpad_left, r = gamepad1.dpad_right, u = gamepad1.dpad_up, ba = gamepad1.a;
            if (l && !pL) startSpot = 0;
            if (r && !pR) startSpot = 1;
            if (u && !pU) cell = 1 - cell;
            if (ba && !pA) shoot = !shoot;
            pL = l; pR = r; pU = u; pA = ba;

            Pose start = startPose(a, startSpot);
            robot.localizer.setPose(start);
            robot.update();
            telemetry.addData("Alliance", a);
            telemetry.addData("Start (D-pad L/R)", startName(a, startSpot) + " " + start);
            telemetry.addData("Target (D-pad up)", cellName(a, cell));
            telemetry.addData("Shoot preloads (A)", shoot ? "YES" : "NO - park only");
            telemetry.addData("Shoot spot", shootPose(a, startSpot, cell));
            telemetry.addData("Park", parkPose(a));
            telemetry.addLine("Place robot on the start pose, touching the wall, keep it still.");
            telemetry.update();
            sleep(20);
        }
        if (isStopRequested()) return;

        robot.localizer.setPose(startPose(a, startSpot));
        try {
            if (shoot) {
                robot.shooter.setPreset(AUTO_PRESET);
                robot.shooter.setSpinning(true); // spin up while driving
                boolean there = goTo(shootPose(a, startSpot, cell), AUTO_MAX_POWER, AUTO_MOVE_TIMEOUT_S);
                if (there) robot.shooter.startShot(PRELOAD_COUNT, true); // never shoot from the wrong spot
                ElapsedTime t = new ElapsedTime();
                while (opModeIsActive() && robot.shooter.isBusy() && t.seconds() < AUTO_SHOT_TIMEOUT_S) {
                    robot.update();
                    status("Shooting");
                }
                if (robot.shooter.isBusy()) { // timed out or stopping: stop the Transfer first, then close the gate
                    robot.shooter.cancel();
                    while (opModeIsActive() && robot.shooter.isBusy()) {
                        robot.update();
                    }
                }
                robot.shooter.setSpinning(false);
            }
            // LEAVE + PARK (no wall contact, partly in LOADING ZONE)
            goTo(parkPose(a), AUTO_MAX_POWER, AUTO_MOVE_TIMEOUT_S);
            robot.hw.stopDrive();
            // stay still for the rest of AUTO (G403) but keep the pose fresh
            while (opModeIsActive()) {
                robot.update();
                status("Done");
            }
        } finally {
            PoseStorage.save(robot.localizer.getPose(), a);
            robot.stopAll();
        }
    }

    private void status(String s) {
        telemetry.addData("Status", s);
        telemetry.addData("Pose", robot.localizer.getPose());
        telemetry.addData("Flywheel rpm", "%.0f / %.0f", robot.shooter.getRpm(), robot.shooter.getTargetRpm());
        telemetry.addData("Shooter", robot.shooter.getState() + " fed " + robot.shooter.getBallsFed());
        telemetry.update();
    }

    /** Proportional go-to-pose. Returns true if it reached the tolerance before the timeout. */
    protected boolean goTo(Pose target, double maxPower, double timeoutS) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < timeoutS) {
            robot.update();
            Pose p = robot.localizer.getPose();
            double ex = target.x - p.x;
            double ey = target.y - p.y;
            double dist = Math.hypot(ex, ey);
            double eh = Pose.wrap(target.h - p.h);
            if (dist < AUTO_POS_TOL_IN && Math.abs(eh) < AUTO_HEADING_TOL_RAD) {
                robot.hw.stopDrive();
                return true;
            }
            // field error -> robot frame
            double c = Math.cos(p.h), s = Math.sin(p.h);
            double xr = c * ex + s * ey;
            double yr = -s * ex + c * ey;
            double vx = xr * AUTO_KP_POS, vy = yr * AUTO_KP_POS;
            double mag = Math.hypot(vx, vy);
            if (dist < AUTO_POS_TOL_IN) {
                vx = 0; vy = 0;
            } else if (mag > maxPower) {
                vx *= maxPower / mag; vy *= maxPower / mag;
            } else if (mag < AUTO_MIN_POWER && mag > 1e-6) {
                vx *= AUTO_MIN_POWER / mag; vy *= AUTO_MIN_POWER / mag;
            }
            double turn = eh * AUTO_KP_HEADING;
            if (Math.abs(eh) < AUTO_HEADING_TOL_RAD) turn = 0;
            else if (Math.abs(turn) < AUTO_MIN_TURN) turn = Math.signum(eh) * AUTO_MIN_TURN;
            turn = Math.max(-AUTO_MAX_TURN, Math.min(AUTO_MAX_TURN, turn));
            robot.hw.driveRobot(vx, vy, turn);

            telemetry.addData("goTo target", target);
            telemetry.addData("Pose", p);
            telemetry.addData("Error in / deg", "%.1f / %.1f", dist, Math.toDegrees(eh));
            telemetry.update();
        }
        robot.hw.stopDrive();
        return false;
    }
}
