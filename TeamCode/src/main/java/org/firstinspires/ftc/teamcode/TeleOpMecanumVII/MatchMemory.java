package org.firstinspires.ftc.teamcode.TeleOpMecanumVII;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.HiveCalc.Alliance;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.PositStorage;

/**
 * Hands the alliance and the robot pose from a Rocket League auto to the Rocket League TeleOp.
 * Writes into the existing PoseStorage and PositStorage too, so the older OpModes see it as well.
 *
 * Static fields survive between OpModes while the Robot Controller app keeps running.
 */
public final class MatchMemory {

    /** Alliance of the last auto that ran. */
    public static Alliance alliance = Alliance.RED;
    /** True once any Rocket League auto has set the alliance. */
    public static boolean allianceSetByAuto = false;

    private MatchMemory() { }

    public static void savePose(Pose pose) {
        PoseStorage.save(pose.x(), pose.y(), pose.heading());
        PositStorage.autonomousEndPose = pose;
    }

    public static void saveAlliance(Alliance a) {
        alliance = a;
        allianceSetByAuto = true;
    }
}
