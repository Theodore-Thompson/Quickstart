package org.firstinspires.ftc.teamcode.AutonomousOpMode;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path; /**
 * For this exercise, you'll be writing an autonomous opmode using PedroPath and the Ivy command system.
 * The robot will, from its starting position, drive to a scoring position, turn on a motor to fire pollen, then move to its park position.
 *
 */
public class Paths {

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    public static final Pose startRed = poseFactory.of(9, 84, 90);
    public static final Pose startBlue = poseFactory.of(135, 60, 270);
    public static final Pose path1 = poseFactory.of(48.7436, 22.1622, 90);
    public static final Pose point2Start = poseFactory.of(48.7436, 22.1622, 90);
    public static final Pose point2 = poseFactory.of(8.1797, 7.0125, -270);
    public static final Pose point2Control1 = poseFactory.of(30.1832, 59.3324, 0);
    public static final Pose point3Start = poseFactory.of(8.1797, 7.0125, 90);
    public static final Pose point3 = poseFactory.of(41.2986, 122.1168, -60);
    public static final Pose point4Start = poseFactory.of(41.2986, 122.1168, -50);
    public static final Pose point4 = poseFactory.of(57.1588, 9.7509, -270);
    public static final Pose point4Control1 = poseFactory.of(69.6228, 111.6617, 0);
    public static final Pose point5Start = poseFactory.of(57.1588, 9.7509, -270);
    public static final Pose point5 = poseFactory.of(7.5548, 97.6119, 0);
    public static final Pose point5Control1 = poseFactory.of(14.2369, 45.7069, 0);

    public static final Pose parkR = poseFactory.of(12, 36, 180);

    // Blue PARK position
    public static final Pose parkB = poseFactory.of(132, 108, 0);




    // Path methods
    public static Path path1Red() {
        return line(startRed, path1).linear(startRed, path1);
    }

    public static Path path2() {
        return line(point2Start, point2).linear(point2Start, point2);
    }

    public static Path pathS() {
        return line(point2, path1).linear(point2, path1);
    }
    public static Path path3() {
        return line(point3Start, point3).linear(point3Start, point3);
    }

    public static Path path4() {
        return curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public static Path path5() {
        return curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }
    public static Path parkR(){
        return curve(startRed, parkR).linear(startRed, parkR);
    }
    public static Path parkB(){
        return curve(startBlue, parkB).linear(startBlue, parkB);
    }


}
