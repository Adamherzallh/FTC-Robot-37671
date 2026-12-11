package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/**
 * Two dead-wheel pods + IMU heading.
 *
 * Robot frame: +x forward, +y left, heading CCW positive. Field frame: see RobotConstants.
 *
 * A point at robot-frame (px, py) moves by dtheta * (-py, +px) when the robot turns dtheta about its centre.
 *   forward pod at (0, +Yf):  reads dx - Yf*dtheta   =>  dx = reading + Yf*dtheta
 *   sideways pod at (Xs, 0):  reads dy + Xs*dtheta   =>  dy = reading - Xs*dtheta
 * (Yf = FWD_POD_Y_MM > 0 = left of centre; Xs = SIDE_POD_X_MM < 0 = behind centre.)
 * The robot-frame step is rotated into the field by the mid-step heading and added to the pose.
 */
public class Localizer {
    private final RobotHardware hw;
    private final double yfIn = FWD_POD_Y_MM / MM_PER_IN;
    private final double xsIn = SIDE_POD_X_MM / MM_PER_IN;
    private final double inPerTick = 1.0 / (POD_TICKS_PER_MM * MM_PER_IN) * POD_SCALE_FUDGE;

    private double x, y, heading;
    private double yawOffset = 0;
    private int lastFwd, lastSide;

    public Localizer(RobotHardware hw) {
        this.hw = hw;
        setPose(new Pose(0, 0, 0));
    }

    /** Make the current robot position/heading equal to p (robot should be still). */
    public void setPose(Pose p) {
        x = p.x;
        y = p.y;
        heading = Pose.wrap(p.h);
        hw.clearCache(); // baseline must be fresh (bulk caching is MANUAL)
        yawOffset = heading - hw.getRawYaw();
        lastFwd = hw.fwdPodTicks();
        lastSide = hw.sidePodTicks();
    }

    /** Re-zero only the heading (keeps x, y). */
    public void setHeading(double h) {
        setPose(new Pose(x, y, h));
    }

    public void update() {
        int f = hw.fwdPodTicks();
        int s = hw.sidePodTicks();
        double fwdReading = (f - lastFwd) * FWD_POD_SIGN * inPerTick;
        double sideReading = (s - lastSide) * SIDE_POD_SIGN * inPerTick;
        lastFwd = f;
        lastSide = s;

        double newHeading = Pose.wrap(hw.getRawYaw() + yawOffset);
        double dTheta = Pose.wrap(newHeading - heading);

        double dxRobot = fwdReading + yfIn * dTheta;
        double dyRobot = sideReading - xsIn * dTheta;

        double mid = heading + dTheta / 2.0;
        double c = Math.cos(mid), sn = Math.sin(mid);
        x += dxRobot * c - dyRobot * sn;
        y += dxRobot * sn + dyRobot * c;
        heading = newHeading;
    }

    public Pose getPose() {
        return new Pose(x, y, heading);
    }
}
