package org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.HiveCalc;
import org.firstinspires.ftc.teamcode.HiveCalc.Alliance;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.AutoPoses;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.MatchMemory;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Mechanisms;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Shared setup for every Rocket League auto: Pedro follower, Ivy scheduler, shooter/intake,
 * pose + alliance hand-off to the TeleOp, and telemetry.
 * Each auto only says its alliance and its command sequence.
 */
public abstract class RocketAutoBase extends OpMode {

    // =====================================================================
    // TIMING (milliseconds) - TUNE
    // =====================================================================
    /** Any single path gives up after this long, so the auto can never get stuck. */
    public static final double PATH_TIMEOUT_MS = 6000;
    /** Longest wait for the flywheel to reach speed before firing anyway. */
    public static final double SPINUP_TIMEOUT_MS = 2500;
    /** How long to feed pollen into the flywheel per volley. */
    public static final double FEED_MS = 2000;
    /** How long to keep the intake running after arriving at the pickup spot. */
    public static final double COLLECT_MS = 2500;
    /** 0 = shooter RPM from the distance formula. Above 0 = always use this RPM in auto. */
    public static final double AUTO_FIXED_RPM = 0;

    protected Follower follower;
    protected Mechanisms mech;
    private String step = "waiting for start";

    /** Which alliance this auto is for. */
    protected abstract Alliance alliance();

    /** The full routine, built from the helpers below. */
    protected abstract Command routine();

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        mech = new Mechanisms(hardwareMap);
        mech.setFixedRPM(AUTO_FIXED_RPM);

        follower.setPose(AutoPoses.start(alliance()));
        follower.update();
        MatchMemory.saveAlliance(alliance());

        telemetry.addData("Auto", getClass().getSimpleName());
        telemetry.addData("Alliance", alliance());
        telemetry.addData("Start pose", poseText(AutoPoses.start(alliance())));
        telemetry.update();
    }

    @Override
    public void start() {
        resetRuntime();
        schedule(routine());
    }

    @Override
    public void loop() {
        follower.update();
        Pose p = follower.pose();
        double distance = HiveCalc.getDistance(p.x(), p.y(), alliance());
        mech.update(distance, getRuntime());
        Scheduler.execute();
        MatchMemory.savePose(p);

        telemetry.addData("Step", step);
        telemetry.addData("Pose", poseText(p));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Distance to Hive (in)", "%.1f", distance);
        telemetry.addData("Shooter RPM", "target %.0f / actual %.0f %s",
                mech.targetRPM(), mech.actualRPM(), mech.ready() ? "READY" : "");
        if (mech.fault() != null) {
            telemetry.addData("SHOOTER FAULT", mech.fault());
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        MatchMemory.savePose(follower.pose());
        mech.stopAll();
        Scheduler.reset();
    }

    // =====================================================================
    // BUILDING BLOCKS
    // =====================================================================

    /** Label shown on telemetry. */
    protected Command label(String text) {
        return instant(() -> step = text);
    }

    /** Follow a path, but never for longer than PATH_TIMEOUT_MS. */
    protected Command drive(Path path) {
        return race(follow(follower, path), waitMs(PATH_TIMEOUT_MS));
    }

    /** Spin up, wait for speed (or timeout), feed for FEED_MS, then stop. */
    protected Command shoot() {
        return sequential(
                label("shooting: spin up"),
                instant(() -> mech.shooterOn(getRuntime())),
                race(waitUntil(() -> mech.ready()), waitMs(SPINUP_TIMEOUT_MS)),
                label("shooting: feeding"),
                instant(() -> mech.fire()),
                waitMs(FEED_MS),
                instant(() -> {
                    mech.stopFeed();
                    mech.shooterOff();
                })
        );
    }

    /** Start the shooter early (e.g. while driving to the shooting spot). */
    protected Command spinUp() {
        return instant(() -> mech.shooterOn(getRuntime()));
    }

    protected Command intakeOn() {
        return instant(() -> mech.intakeIn());
    }

    protected Command intakeOff() {
        return instant(() -> mech.stopFeed());
    }

    protected Command pause(double ms) {
        return waitMs(ms);
    }

    private static String poseText(Pose p) {
        return String.format("x %.1f  y %.1f  h %.1f deg", p.x(), p.y(), Math.toDegrees(p.heading()));
    }
}
