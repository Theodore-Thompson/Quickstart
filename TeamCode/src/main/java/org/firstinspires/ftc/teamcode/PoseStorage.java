package org.firstinspires.ftc.teamcode;

/**
 * Hands the robot pose from one OpMode to the next (Autonomous -> TeleOp).
 *
 * Static fields survive between OpModes while the Robot Controller app keeps running.
 * They are lost if the app restarts or the Control Hub reboots; TeleOp then falls back to its
 * default start pose.
 *
 * USE IN YOUR AUTONOMOUS (call every loop, and again in stop()):
 *
 *     Pose p = follower.pose();
 *     PoseStorage.save(p.x(), p.y(), p.heading());
 */
public final class PoseStorage {

    private static double x = 0;
    private static double y = 0;
    private static double heading = 0;
    private static long savedAtMs = 0;

    private PoseStorage() { }

    public static void save(double newX, double newY, double newHeading) {
        x = newX;
        y = newY;
        heading = newHeading;
        savedAtMs = System.currentTimeMillis();
    }

    /** True if a pose was saved no more than maxAgeMs ago. */
    public static boolean hasRecent(long maxAgeMs) {
        return savedAtMs != 0 && (System.currentTimeMillis() - savedAtMs) <= maxAgeMs;
    }

    public static double getX() {
        return x;
    }

    public static double getY() {
        return y;
    }

    public static double getHeading() {
        return heading;
    }

    public static void clear() {
        savedAtMs = 0;
    }
}