package org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Auto;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.HiveCalc;
import org.firstinspires.ftc.teamcode.HiveCalc.Alliance;

/**
 * Every pose and path used by the Rocket League autos. TUNE THE NUMBERS HERE ON THE FIELD.
 *
 * Pedro coordinates, inches, field is 144 x 144. Headings in degrees.
 * Only RED poses are written out. BLUE poses are the RED ones mirrored across the field
 * centre line x = 72 (x -> 144 - x, heading -> 180 - heading).
 *
 * The RED numbers start from the team's existing Paths.java:
 *   start   = Paths.start   (48.07, 6.31, 90)
 *   pickup  = Paths.point2  (8.18, 7.01, 90)   the corner AutoCodeStrat1 collects from
 *   parkNear = Paths.parkR  (12, 36, 180)
 */
public final class AutoPoses {

    private static final PoseFactory pf = PoseFactory.degrees();
    private static final double FIELD = 144.0;

    private AutoPoses() { }

    // =====================================================================
    // RED POSES (blue is mirrored automatically)
    // =====================================================================
    public static final Pose RED_START = pf.of(48.0686, 6.3125, 90);

    /** PARK 1: near park, low on the alliance wall (same spot as Paths.parkR). */
    public static final Pose RED_PARK_NEAR = pf.of(12, 36, 180);
    /** PARK 2: far park, high on the alliance wall. */
    public static final Pose RED_PARK_FAR = pf.of(12, 108, 180);
    /** Bend point for the far park so the robot swings wide of the Hive. */
    private static final Pose RED_PARK_FAR_CONTROL = pf.of(20, 60, 0);

    /** Where the robot stops to shoot. Heading is filled in to face the Hive. */
    private static final double RED_SCORE_X = 40;
    private static final double RED_SCORE_Y = 40;

    /** Pickup spot (Paths.point2) and the bend point on the way there. */
    public static final Pose RED_PICKUP = pf.of(8.1797, 7.0125, 90);
    private static final Pose RED_PICKUP_CONTROL = pf.of(20, 30, 0);

    // =====================================================================
    // POSES BY ALLIANCE
    // =====================================================================

    public static Pose start(Alliance a) { return side(RED_START, a); }
    public static Pose parkNear(Alliance a) { return side(RED_PARK_NEAR, a); }
    public static Pose parkFar(Alliance a) { return side(RED_PARK_FAR, a); }
    public static Pose pickup(Alliance a) { return side(RED_PICKUP, a); }

    /** Shooting spot, turned so the shooter faces this alliance's Hive (HiveCalc coordinates). */
    public static Pose score(Alliance a) {
        double x = a == Alliance.RED ? RED_SCORE_X : FIELD - RED_SCORE_X;
        double y = RED_SCORE_Y;
        return new Pose(x, y, HiveCalc.getTargetHeading(x, y, a));
    }

    // =====================================================================
    // PATHS
    // =====================================================================

    /** Start -> near park (straight line). */
    public static Path startToParkNear(Alliance a) {
        return line(start(a), parkNear(a)).linear(start(a), parkNear(a));
    }

    /** Start -> far park, curving wide of the Hive. */
    public static Path startToParkFar(Alliance a) {
        Pose c = side(RED_PARK_FAR_CONTROL, a);
        return curve(start(a), c, parkFar(a)).linear(start(a), parkFar(a));
    }

    /** Start -> shooting spot. */
    public static Path startToScore(Alliance a) {
        return line(start(a), score(a)).linear(start(a), score(a));
    }

    /** Shooting spot -> pickup corner. */
    public static Path scoreToPickup(Alliance a) {
        Pose c = side(RED_PICKUP_CONTROL, a);
        return curve(score(a), c, pickup(a)).linear(score(a), pickup(a));
    }

    /** Pickup corner -> shooting spot. */
    public static Path pickupToScore(Alliance a) {
        Pose c = side(RED_PICKUP_CONTROL, a);
        return curve(pickup(a), c, score(a)).linear(pickup(a), score(a));
    }

    /** Shooting spot -> near park. */
    public static Path scoreToParkNear(Alliance a) {
        return line(score(a), parkNear(a)).linear(score(a), parkNear(a));
    }

    /** Shooting spot -> far park. */
    public static Path scoreToParkFar(Alliance a) {
        Pose c = side(RED_PARK_FAR_CONTROL, a);
        return curve(score(a), c, parkFar(a)).linear(score(a), parkFar(a));
    }

    // =====================================================================

    /** RED pose as-is, or mirrored across x = 72 for BLUE. */
    static Pose side(Pose redPose, Alliance a) {
        if (a == Alliance.RED) {
            return redPose;
        }
        return new Pose(FIELD - redPose.x(), redPose.y(), HiveCalc.normalizeAngle(Math.PI - redPose.heading()));
    }
}
