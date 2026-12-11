package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

/** Hardware init + low-level helpers. Call clearCache() once per loop (Robot.update does). */
public class RobotHardware {
    public final DcMotorEx lf, lb, rf, rb, intake, transfer, flywheel;
    public final ServoImplEx hood, gate;
    public final IMU imu;
    private final List<LynxModule> hubs;

    private final ElapsedTime clock = new ElapsedTime();
    private double transferCmd = 0;
    private double transferCurrent = 0;
    private double lastCurrentRead = -1;
    private double overSince = -1;
    private double cutoffUntil = -1;
    private double lastFeedersOn = -1e9;

    public RobotHardware(HardwareMap map) {
        hubs = map.getAll(LynxModule.class);
        for (LynxModule m : hubs) m.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        lf = map.get(DcMotorEx.class, LF);
        lb = map.get(DcMotorEx.class, LB);
        rf = map.get(DcMotorEx.class, RF);
        rb = map.get(DcMotorEx.class, RB);
        lf.setDirection(DIR_LF);
        lb.setDirection(DIR_LB);
        rf.setDirection(DIR_RF);
        rb.setDirection(DIR_RB);
        for (DcMotorEx m : new DcMotorEx[]{lf, lb, rf, rb}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Intake/transfer run open-loop; their encoder ports carry the odometry pods.
        intake = map.get(DcMotorEx.class, INTAKE);
        transfer = map.get(DcMotorEx.class, TRANSFER);
        intake.setDirection(DIR_INTAKE);
        transfer.setDirection(DIR_TRANSFER);
        for (DcMotorEx m : new DcMotorEx[]{intake, transfer}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        flywheel = map.get(DcMotorEx.class, FLYWHEEL);
        flywheel.setDirection(DIR_FLYWHEEL);
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        if (USE_CUSTOM_PIDF) {
            flywheel.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(FLYWHEEL_P, FLYWHEEL_I, FLYWHEEL_D, FLYWHEEL_F));
        }

        hood = map.get(ServoImplEx.class, HOOD_SERVO);
        gate = map.get(ServoImplEx.class, GATE_SERVO);
        PwmControl.PwmRange range = new PwmControl.PwmRange(SERVO_PWM_MIN_US, SERVO_PWM_MAX_US);
        hood.setPwmRange(range);
        gate.setPwmRange(range);
        gate.setPosition(Math.max(0.0, Math.min(1.0, GATE_CLOSED_POS)));
        hood.setPosition(PRESET_HOOD[AUTO_PRESET]);

        imu = map.get(IMU.class, IMU_NAME);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(IMU_LOGO, IMU_USB)));
        imu.resetYaw();
    }

    public void clearCache() {
        for (LynxModule m : hubs) m.clearBulkCache();
    }

    // ------------------------------------------------------------------ sensors
    public double getRawYaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }

    public int fwdPodTicks() {
        return podTicks(FWD_POD_ON_INTAKE_PORT);
    }

    public int sidePodTicks() {
        return podTicks(SIDE_POD_ON_INTAKE_PORT);
    }

    /** Pod count independent of the motor's direction setting (the SDK negates counts for REVERSE). */
    private int podTicks(boolean onIntake) {
        DcMotorEx m = onIntake ? intake : transfer;
        boolean rev = (onIntake ? DIR_INTAKE : DIR_TRANSFER) == DcMotorSimple.Direction.REVERSE;
        return rev ? -m.getCurrentPosition() : m.getCurrentPosition();
    }

    public double getTransferCurrentA() {
        return transferCurrent;
    }

    public boolean isTransferCut() {
        return clock.seconds() < cutoffUntil;
    }

    // ------------------------------------------------------------------ drive
    /** Robot-centric. x forward, y left, turn CCW positive. Powers are normalised to +-1. */
    public void driveRobot(double x, double y, double turn) {
        double plf = x - y - turn;
        double plb = x + y - turn;
        double prf = x + y + turn;
        double prb = x - y + turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(plf), Math.abs(plb)),
                Math.max(Math.abs(prf), Math.abs(prb))));
        lf.setPower(plf / max);
        lb.setPower(plb / max);
        rf.setPower(prf / max);
        rb.setPower(prb / max);
    }

    /**
     * Field-centric. (fwd, left) is the stick in the driver's frame; driverRelHeading is the robot heading
     * relative to the driver's "forward" direction (0 = robot faces away from the driver).
     */
    public void driveFieldCentric(double fwd, double left, double turn, double driverRelHeading) {
        double c = Math.cos(driverRelHeading), s = Math.sin(driverRelHeading);
        // rotate stick vector by -heading
        double x = fwd * c + left * s;
        double y = -fwd * s + left * c;
        driveRobot(x, y, turn);
    }

    public void stopDrive() {
        driveRobot(0, 0, 0);
    }

    // ------------------------------------------------------------------ intake / transfer
    public void setIntakePower(double p) {
        if (p != 0) lastFeedersOn = clock.seconds();
        intake.setPower(p);
    }

    /** Requested transfer power; the current guard in updateTransferGuard may cut it. */
    public void setTransferPower(double p) {
        if (p != 0) lastFeedersOn = clock.seconds();
        transferCmd = p;
    }

    /** Seconds since the Transfer/intake was last commanded on (large if never). */
    public double secondsSinceFeedersOn() {
        return clock.seconds() - lastFeedersOn;
    }

    public void stopFeeders() {
        intake.setPower(0);
        transferCmd = 0;
        transfer.setPower(0);
    }

    /** Call once per loop. Cuts the transfer when its current stays over the limit (stalled/blocked ball). */
    public void updateTransferGuard() {
        double now = clock.seconds();
        if (lastCurrentRead < 0 || now - lastCurrentRead >= CURRENT_POLL_S) {
            transferCurrent = transfer.getCurrent(CurrentUnit.AMPS);
            lastCurrentRead = now;
        }
        if (now < cutoffUntil) {
            transfer.setPower(0);
            return;
        }
        if (transferCmd != 0 && transferCurrent > TRANSFER_CURRENT_LIMIT_A) {
            if (overSince < 0) overSince = now;
            else if (now - overSince > TRANSFER_STALL_TIME_S) {
                cutoffUntil = now + TRANSFER_CUTOFF_TIME_S;
                overSince = -1;
                transfer.setPower(0);
                return;
            }
        } else {
            overSince = -1;
        }
        transfer.setPower(transferCmd);
    }

    // ------------------------------------------------------------------ gate / hood
    public void setGateOpen(boolean open) {
        double p = open ? GATE_OPEN_POS : GATE_CLOSED_POS;
        gate.setPosition(Math.max(0.0, Math.min(1.0, p)));
    }

    public void setHood(double pos) {
        hood.setPosition(Math.max(HOOD_MIN, Math.min(HOOD_MAX, pos)));
    }
}
