package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Flywheel velocity control, hood presets and a non-blocking shot sequence.
 *
 * Gate rules: gate opens BEFORE the Transfer runs to shoot; Transfer stops BEFORE the gate closes.
 * Sequence: SPINUP -> GATE_OPENING -> (FEEDING -> RECOVER)xN -> STOPPING -> GATE_CLOSING -> IDLE.
 * No ball sensor, so each ball is a timed feed (FEED_PER_BALL_S).
 */
public class Shooter {
    public enum State { IDLE, SPINUP, GATE_OPENING, FEEDING, RECOVER, STOPPING, GATE_CLOSING }

    private final RobotHardware hw;
    private final ElapsedTime timer = new ElapsedTime();

    private State state = State.IDLE;
    private boolean spinning = false;
    private boolean motorUsingEncoder = true;
    private int preset = 1;
    private double rpmTrim = 0;
    private double hoodPos;
    private double lastApplied = Double.NaN;
    private boolean ready = false;
    private boolean gateOpen = false;

    private int ballsToShoot = 0;
    private int ballsFed = 0;
    private boolean offAfterShot = false;

    public Shooter(RobotHardware hw) {
        this.hw = hw;
        this.hoodPos = PRESET_HOOD[preset];
        hw.setHood(hoodPos);
    }

    // ------------------------------------------------------------------ flywheel
    public static double rpmToTicksPerSec(double rpm) {
        return rpm / FLYWHEEL_RATIO * FLYWHEEL_TICKS_PER_REV / 60.0;
    }

    public static double ticksPerSecToRpm(double tps) {
        return tps * 60.0 / FLYWHEEL_TICKS_PER_REV * FLYWHEEL_RATIO;
    }

    public void setSpinning(boolean on) {
        spinning = on;
        if (!on) ready = false;
        applyFlywheel();
    }

    public boolean isSpinning() { return spinning; }

    public double getTargetRpm() {
        return Math.max(0, Math.min(RPM_MAX, PRESET_RPM[preset] + rpmTrim));
    }

    public double getRpm() {
        return ticksPerSecToRpm(hw.flywheel.getVelocity());
    }

    /** True when at speed (hysteresis: enters within AT_SPEED_ENTER_RPM, leaves beyond AT_SPEED_EXIT_RPM). */
    public boolean isReady() { return spinning && ready; }

    private void applyFlywheel() {
        if (spinning) {
            if (!motorUsingEncoder) {
                hw.flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                motorUsingEncoder = true;
            }
            double target = getTargetRpm();
            if (target != lastApplied) {
                hw.flywheel.setVelocity(rpmToTicksPerSec(target));
                lastApplied = target;
            }
        } else {
            // power 0 in open-loop mode so the wheel coasts (FLOAT) instead of the velocity loop braking it
            if (motorUsingEncoder) {
                hw.flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motorUsingEncoder = false;
            }
            hw.flywheel.setPower(0);
            lastApplied = Double.NaN;
        }
    }

    // ------------------------------------------------------------------ presets / hood
    public int getPreset() { return preset; }

    public void setPreset(int p) {
        preset = Math.max(0, Math.min(PRESET_RPM.length - 1, p));
        rpmTrim = 0;
        hoodPos = PRESET_HOOD[preset];
        hw.setHood(hoodPos);
        applyFlywheel();
    }

    public void trimRpm(double delta) {
        rpmTrim += delta;
        applyFlywheel();
    }

    public void trimHood(double delta) {
        hoodPos = Math.max(HOOD_MIN, Math.min(HOOD_MAX, hoodPos + delta));
        hw.setHood(hoodPos);
    }

    public double getHood() { return hoodPos; }

    // ------------------------------------------------------------------ gate
    public boolean isGateOpen() { return gateOpen; }

    public void setGateOpen(boolean open) {
        gateOpen = open;
        hw.setGateOpen(open);
    }

    // ------------------------------------------------------------------ shot sequence
    public State getState() { return state; }

    public boolean isBusy() { return state != State.IDLE; }

    public int getBallsFed() { return ballsFed; }

    public int getBallsToShoot() { return ballsToShoot; }

    /** Start shooting n balls. Turns the flywheel on if it is off. If offAfter, flywheel stops at the end. */
    public void startShot(int n, boolean offAfter) {
        if (isBusy() || n <= 0) return;
        hw.stopFeeders(); // every shot starts with stopped feeders (gate opens before the Transfer runs)
        ballsToShoot = n;
        ballsFed = 0;
        offAfterShot = offAfter;
        if (!spinning) setSpinning(true);
        state = State.SPINUP;
        timer.reset();
    }

    /** Abort: stops the Transfer first, then closes the gate. */
    public void cancel() {
        if (state == State.IDLE || state == State.STOPPING || state == State.GATE_CLOSING) return;
        enterStopping();
    }

    private void enterStopping() {
        hw.stopFeeders();
        state = State.STOPPING;
        timer.reset();
    }

    private void feed(boolean on) {
        hw.setIntakePower(on ? INTAKE_FEED_POWER : 0);
        hw.setTransferPower(on ? TRANSFER_FEED_POWER : 0);
    }

    /** Call every loop (Robot.update does). */
    public void update() {
        if (spinning) {
            double err = Math.abs(getRpm() - getTargetRpm());
            if (!ready && err <= AT_SPEED_ENTER_RPM) ready = true;
            else if (ready && err > AT_SPEED_EXIT_RPM) ready = false;
        }

        switch (state) {
            case IDLE:
                break;
            case SPINUP:
                if (!isReady() && timer.seconds() > SPINUP_TIMEOUT_S && getRpm() < SHOT_MIN_RPM_FRAC * getTargetRpm()) {
                    state = State.IDLE; // wheel not spinning: abort, gate never opened, nothing fed
                    if (offAfterShot) setSpinning(false);
                } else if (isReady() || timer.seconds() > SPINUP_TIMEOUT_S) {
                    setGateOpen(true);
                    state = State.GATE_OPENING;
                    timer.reset();
                }
                break;
            case GATE_OPENING:
                if (timer.seconds() >= GATE_MOVE_S) {
                    feed(true);
                    state = State.FEEDING;
                    timer.reset();
                }
                break;
            case FEEDING:
                if (hw.isTransferCut()) {
                    timer.reset(); // no ball moves while the current guard has the Transfer cut: don't count it
                } else if (timer.seconds() >= FEED_PER_BALL_S) {
                    ballsFed++;
                    feed(false);
                    state = State.RECOVER;
                    timer.reset();
                }
                break;
            case RECOVER:
                if (ballsFed >= ballsToShoot) {
                    if (timer.seconds() >= TRANSFER_STOP_S) {
                        enterStopping();
                    }
                } else if (timer.seconds() >= RECOVER_MIN_S
                        && (isReady() || (timer.seconds() > RECOVER_TIMEOUT_S
                            && getRpm() >= SHOT_MIN_RPM_FRAC * getTargetRpm()))) {
                    feed(true);
                    state = State.FEEDING;
                    timer.reset();
                } else if (!spinning || timer.seconds() > RECOVER_ABORT_S) {
                    enterStopping(); // flywheel off or never recovered: stop instead of waiting forever
                }
                break;
            case STOPPING:
                // Transfer already stopped; wait before the finger lifts into the ball path
                if (timer.seconds() >= TRANSFER_STOP_S) {
                    setGateOpen(false);
                    state = State.GATE_CLOSING;
                    timer.reset();
                }
                break;
            case GATE_CLOSING:
                if (timer.seconds() >= GATE_MOVE_S) {
                    state = State.IDLE;
                    if (offAfterShot) setSpinning(false);
                }
                break;
        }
    }
}
