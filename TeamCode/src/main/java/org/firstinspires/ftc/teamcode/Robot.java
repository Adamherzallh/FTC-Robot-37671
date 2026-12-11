package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

/** Bundles hardware, localizer and shooter. Call update() once per loop in every OpMode. */
public class Robot {
    public final RobotHardware hw;
    public final Localizer localizer;
    public final Shooter shooter;

    public Robot(HardwareMap map) {
        hw = new RobotHardware(map);
        localizer = new Localizer(hw);
        shooter = new Shooter(hw);
    }

    public void update() {
        hw.clearCache();
        localizer.update();
        shooter.update();
        hw.updateTransferGuard();
    }

    public void stopAll() {
        shooter.cancel();
        shooter.setSpinning(false);
        hw.stopDrive();
        hw.stopFeeders();
        // Transfer must be stopped before the gate closes
        try { Thread.sleep((long) (RobotConstants.TRANSFER_STOP_S * 1000)); }
        catch (InterruptedException e) { Thread.currentThread().interrupt(); }
        hw.setGateOpen(false);
        shooter.setGateOpen(false);
    }
}
