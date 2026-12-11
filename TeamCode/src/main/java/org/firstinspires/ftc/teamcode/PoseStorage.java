package org.firstinspires.ftc.teamcode;

/** Static hand-off from Autonomous to TeleOp (survives between OpModes while the app runs). */
public final class PoseStorage {
    private PoseStorage() {}

    public static Pose pose = new Pose(0, 0, 0);
    public static Alliance alliance = Alliance.RED;
    /** True once an Autonomous saved a pose. TeleOp clears it after using it. */
    public static boolean valid = false;

    public static void save(Pose p, Alliance a) {
        pose = p.copy();
        alliance = a;
        valid = true;
    }
}
