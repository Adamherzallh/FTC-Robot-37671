package org.firstinspires.ftc.teamcode;

/** Field pose: x, y in inches, heading h in radians (CCW positive, 0 = +x). */
public class Pose {
    public double x, y, h;

    public Pose(double x, double y, double h) {
        this.x = x;
        this.y = y;
        this.h = h;
    }

    public Pose copy() {
        return new Pose(x, y, h);
    }

    /** Wrap to (-pi, pi]. */
    public static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a <= -Math.PI) a += 2 * Math.PI;
        return a;
    }

    @Override
    public String toString() {
        return String.format("(%.1f, %.1f, %.0f deg)", x, y, Math.toDegrees(h));
    }
}
