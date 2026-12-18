package org.firstinspires.ftc.teamcode.TeleOpMecanumVII;

import static com.pedropathing.utils.Utils.clamp;
import static org.firstinspires.ftc.teamcode.HiveCalc.normalizeAngle;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.HiveCalc;
import org.firstinspires.ftc.teamcode.HiveCalc.Alliance;
import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.MatchMemory;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Mechanisms;

/**
 * Mark VII - Rocket League. Built on the bones of Mark VI (same motors, Pedro localisation,
 * HiveCalc targets, heading PD and position-hold PD), with Rocket League style controls.
 * All controls are on gamepad1.
 *
 *   RT (analog) ........ GAS: drive forward
 *   LT (analog) ........ BRAKE / REVERSE: drive backward
 *   LEFT STICK X ....... STEER (turns the robot; flips while reversing, like a car)
 *   RIGHT STICK X ...... extra steer (turn in place without touching the stick above)
 *   B (hold) ........... BOOST: full speed (normal top speed is NORMAL_SPEED)
 *   X (hold) ........... POWERSLIDE: left stick X slides the robot sideways (mecanum strafe)
 *   Y (press) .......... BALL CAM: robot locks its heading onto the Hive. With no drive input it
 *                        also holds its spot. Big right-stick input cancels it.
 *   A (hold) ........... JUMP = FIRE: feeds pollen once the shooter is ready (also turns it on)
 *   RB (hold) .......... INTAKE
 *   LB (hold) .......... OUTTAKE
 *   D-pad UP ........... shooter ON / OFF
 *   D-pad RIGHT / LEFT . shooter RPM trim + / -
 *   RIGHT STICK CLICK .. clear RPM trim
 *   D-pad DOWN ......... swap alliance (Red / Blue). Also works during INIT.
 *   BACK ............... reset the pose to the default start pose
 */
@TeleOp(name = "Mark VII - Rocket League", group = "Rocket League")
public class TeleOpRocketLeague extends OpMode {

    // =====================================================================
    // HARDWARE (same names as Mark VI)
    // =====================================================================
    private DcMotor leftDriveB;
    private DcMotor leftDriveF;
    private DcMotor rightDriveB;
    private DcMotor rightDriveF;

    private Mechanisms mech;
    private Follower follower;

    // =====================================================================
    // START POSE
    // =====================================================================
    /** Mark VI start pose, used when no recent pose was handed over by an auto. */
    private static final double DEFAULT_START_X = 10.0;
    private static final double DEFAULT_START_Y = 10.0;
    private static final double DEFAULT_START_HEADING = 0.0;
    /** A pose saved by auto longer ago than this is ignored (milliseconds). */
    private static final long POSE_MAX_AGE_MS = 180_000L;

    // =====================================================================
    // DRIVE FEEL
    // =====================================================================
    /** Top speed without boost. */
    private static final double NORMAL_SPEED = 0.70;
    /** Top speed while holding B. */
    private static final double BOOST_SPEED = 1.00;
    /** How hard the left stick turns the robot. */
    private static final double STEER_SCALE = 0.75;
    /** How hard the left stick slides the robot during a powerslide. */
    private static final double SLIDE_SCALE = 1.00;
    /** true = steering flips while reversing, like a car in Rocket League. */
    private static final boolean CAR_STYLE_REVERSE_STEER = true;
    private static final double STICK_DEADBAND = 0.05;
    private static final double TRIGGER_DEADBAND = 0.05;

    // =====================================================================
    // BALL CAM (Mark VI heading PD + position-hold PD)
    // =====================================================================
    private static final double HEADING_KP = 0.8;
    private static final double HEADING_KD = 0.02;
    /** Minimum turn power while still off-target, to overcome friction. */
    private static final double HEADING_KS = 0.06;
    private static final double HEADING_DEADBAND = Math.toRadians(1.0);
    private static final double AIM_TOLERANCE = Math.toRadians(3.0);
    private static final double MAX_ROTATION_POWER = 0.45;

    private static final double POSITION_KP = 0.06;
    private static final double POSITION_KD = 0.002;
    private static final double MAX_POSITION_POWER = 0.30;

    /** Right stick past this cancels Ball Cam (safety override). */
    private static final double STICK_OVERRIDE = 0.5;

    /** Shooter faces the robot's front. Back = Math.PI, left = Math.PI/2. */
    private static final double SHOOTER_HEADING_OFFSET = 0.0;

    // =====================================================================
    // SHOOTER TRIM
    // =====================================================================
    private static final double RPM_TRIM_STEP = 50.0;
    private static final double RPM_TRIM_LIMIT = 500.0;

    // =====================================================================
    // STATE
    // =====================================================================
    private Alliance alliance = Alliance.RED;
    private String poseSource = "default";

    private boolean ballCam = false;
    private boolean holding = false;
    private double holdX;
    private double holdY;
    private double lastHeadingError = 0;
    private double lastXError = 0;
    private double lastYError = 0;
    private boolean resetAimMemory = true;

    private double lastRuntime = 0;
    private double lastX, lastY, lastHeading;
    private boolean poseValid = false;

    // =====================================================================
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        if (PoseStorage.hasRecent(POSE_MAX_AGE_MS)) {
            follower.setPose(new Pose(PoseStorage.getX(), PoseStorage.getY(), PoseStorage.getHeading()));
            poseSource = "from auto";
        } else {
            follower.setPose(new Pose(DEFAULT_START_X, DEFAULT_START_Y, DEFAULT_START_HEADING));
            poseSource = "default start pose";
        }
        if (MatchMemory.allianceSetByAuto) {
            alliance = MatchMemory.alliance;
        }

        leftDriveB = hardwareMap.get(DcMotor.class, "left_drive_b");
        leftDriveF = hardwareMap.get(DcMotor.class, "left_drive_f");
        rightDriveB = hardwareMap.get(DcMotor.class, "right_drive_b");
        rightDriveF = hardwareMap.get(DcMotor.class, "right_drive_f");

        leftDriveF.setDirection(DcMotor.Direction.FORWARD);
        leftDriveB.setDirection(DcMotor.Direction.FORWARD);
        rightDriveF.setDirection(DcMotor.Direction.REVERSE);
        rightDriveB.setDirection(DcMotor.Direction.REVERSE);

        leftDriveF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftDriveB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDriveF.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDriveB.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        mech = new Mechanisms(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadDownWasPressed()) {
            alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
        }
        telemetry.addData("Status", "Initialized - Mark VII Rocket League");
        telemetry.addData("Alliance", "%s  (D-pad DOWN to swap)", alliance);
        telemetry.addData("Start pose", poseSource);
        telemetry.update();
    }

    @Override
    public void start() {
        resetRuntime();
        lastRuntime = getRuntime();
        resetAimMemory = true;
    }

    // =====================================================================
    @Override
    public void loop() {
        // ---------- 1. LOCALISATION (Mark VI: localizer only, we drive the motors ourselves) ----------
        follower.localizer.update();

        if (gamepad1.backWasPressed()) {
            follower.setPose(new Pose(DEFAULT_START_X, DEFAULT_START_Y, DEFAULT_START_HEADING));
            poseSource = "reset by BACK";
            holding = false;
            resetAimMemory = true;
        }

        Pose pose = follower.pose();
        double robotX = pose.x();
        double robotY = pose.y();
        double robotHeading = pose.heading();
        lastX = robotX;
        lastY = robotY;
        lastHeading = robotHeading;
        poseValid = true;
        PoseStorage.save(robotX, robotY, robotHeading);

        // ---------- 2. TIMING ----------
        double now = getRuntime();
        double dt = now - lastRuntime;
        lastRuntime = now;
        if (dt <= 0.001) {
            dt = 0.02;
        }

        // ---------- 3. BUTTONS ----------
        if (gamepad1.dpadDownWasPressed()) {
            alliance = alliance == Alliance.RED ? Alliance.BLUE : Alliance.RED;
            resetAimMemory = true;
        }
        if (gamepad1.yWasPressed()) {
            ballCam = !ballCam;
            holding = false;
            resetAimMemory = true;
        }
        if (ballCam && Math.abs(gamepad1.right_stick_x) > STICK_OVERRIDE) {
            ballCam = false;
            holding = false;
        }
        if (gamepad1.dpadUpWasPressed()) {
            mech.toggleShooter(now);
        }
        if (gamepad1.aWasPressed()) {
            mech.shooterOn(now);
        }
        if (gamepad1.dpadRightWasPressed()) {
            mech.addTrim(RPM_TRIM_STEP, RPM_TRIM_LIMIT);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            mech.addTrim(-RPM_TRIM_STEP, RPM_TRIM_LIMIT);
        }
        if (gamepad1.rightStickButtonWasPressed()) {
            mech.clearTrim();
        }

        // ---------- 4. HIVE GEOMETRY (HiveCalc, as in Mark VI) ----------
        double distance = HiveCalc.getDistance(robotX, robotY, alliance);
        double desiredHeading = normalizeAngle(
                HiveCalc.getTargetHeading(robotX, robotY, alliance) - SHOOTER_HEADING_OFFSET);
        double headingError = normalizeAngle(desiredHeading - robotHeading);
        boolean aimed = Math.abs(headingError) < AIM_TOLERANCE;

        // ---------- 5. ROCKET LEAGUE INPUTS ----------
        boolean boost = gamepad1.b;
        boolean powerslide = gamepad1.x;
        double speed = boost ? BOOST_SPEED : NORMAL_SPEED;

        double gas = deadband(gamepad1.right_trigger, TRIGGER_DEADBAND);
        double brake = deadband(gamepad1.left_trigger, TRIGGER_DEADBAND);
        double throttle = gas - brake;                         // + forward, - reverse
        double steerStick = deadband(gamepad1.left_stick_x, STICK_DEADBAND);
        double extraSteer = deadband(gamepad1.right_stick_x, STICK_DEADBAND);

        double forward = throttle * speed;                     // robot-centric, like a car
        double strafe = 0;                                     // + = right
        double steer;

        if (powerslide) {
            strafe = steerStick * SLIDE_SCALE * speed;
            steer = extraSteer * STEER_SCALE;
        } else {
            double s = steerStick;
            if (CAR_STYLE_REVERSE_STEER && throttle < -0.1) {
                s = -s;                                        // back up like a car
            }
            steer = (s + extraSteer) * STEER_SCALE;
        }

        // ---------- 6. BALL CAM (heading PD + position hold from Mark VI) ----------
        double turn;                                           // + = clockwise
        if (ballCam) {
            if (resetAimMemory) {
                lastHeadingError = headingError;
            }
            double derivative = (headingError - lastHeadingError) / dt;
            double pid = 0;
            if (Math.abs(headingError) >= HEADING_DEADBAND) {
                pid = HEADING_KP * headingError + HEADING_KD * derivative
                        + Math.signum(headingError) * HEADING_KS;
            }
            pid = clamp(pid, -MAX_ROTATION_POWER, MAX_ROTATION_POWER);
            turn = -pid;                                       // heading is CCW+, mixer is CW+
            lastHeadingError = headingError;

            boolean driverMoving = Math.abs(forward) > 0 || Math.abs(strafe) > 0;
            if (driverMoving) {
                holding = false;
            } else {
                if (!holding) {
                    holding = true;
                    holdX = robotX;
                    holdY = robotY;
                    lastXError = 0;
                    lastYError = 0;
                }
                double xError = holdX - robotX;
                double yError = holdY - robotY;
                double fieldX = clamp(POSITION_KP * xError + POSITION_KD * (xError - lastXError) / dt,
                        -MAX_POSITION_POWER, MAX_POSITION_POWER);
                double fieldY = clamp(POSITION_KP * yError + POSITION_KD * (yError - lastYError) / dt,
                        -MAX_POSITION_POWER, MAX_POSITION_POWER);
                lastXError = xError;
                lastYError = yError;

                // Field -> robot frame. Heading 0 faces +X, robot's left is +90 deg.
                double cos = Math.cos(robotHeading);
                double sin = Math.sin(robotHeading);
                forward = fieldX * cos + fieldY * sin;
                double left = -fieldX * sin + fieldY * cos;
                strafe = -left;
            }
        } else {
            turn = steer;
            holding = false;
            lastHeadingError = headingError;
        }
        resetAimMemory = false;

        // ---------- 7. MECANUM MIX (same as Mark V) ----------
        double lf = forward + strafe + turn;
        double lb = forward - strafe + turn;
        double rf = forward - strafe - turn;
        double rb = forward + strafe - turn;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(lf), Math.abs(lb)),
                Math.max(Math.abs(rf), Math.abs(rb))));
        leftDriveF.setPower(lf / max);
        leftDriveB.setPower(lb / max);
        rightDriveF.setPower(rf / max);
        rightDriveB.setPower(rb / max);

        // ---------- 8. SHOOTER + FEED ----------
        mech.update(distance, now);

        boolean fireRequested = gamepad1.a;
        boolean firing = fireRequested && mech.ready();
        if (firing) {
            mech.fire();
        } else if (gamepad1.left_bumper) {
            mech.outtake();
        } else if (gamepad1.right_bumper) {
            mech.intakeIn();
        } else {
            mech.stopFeed();
        }

        // ---------- 9. TELEMETRY ----------
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg (%s)",
                robotX, robotY, Math.toDegrees(robotHeading), poseSource);
        telemetry.addData("Drive", "%s%s  throttle %.2f",
                boost ? "BOOST " : "", powerslide ? "POWERSLIDE " : "", throttle);
        telemetry.addData("Ball Cam", ballCam
                ? (aimed ? "ON - LOCKED" : "ON - turning") + (holding ? " (holding spot)" : "")
                : "OFF");
        telemetry.addData("Aim error (deg)", "%.1f", Math.toDegrees(headingError));
        telemetry.addData("Distance to Hive (in)", "%.1f", distance);
        if (mech.fault() != null) {
            telemetry.addData("SHOOTER FAULT", mech.fault());
        }
        telemetry.addData("Shooter", !mech.shooterEnabled() ? "OFF" : (mech.ready() ? "READY" : "SPINNING UP"));
        telemetry.addData("Shooter RPM", "target %.0f / actual %.0f (trim %+.0f)",
                mech.targetRPM(), mech.actualRPM(), mech.rpmTrim());
        telemetry.addData("Firing", firing ? "YES" : (fireRequested ? "waiting for shooter" : "no"));
        telemetry.update();
    }

    @Override
    public void stop() {
        leftDriveF.setPower(0);
        leftDriveB.setPower(0);
        rightDriveF.setPower(0);
        rightDriveB.setPower(0);
        mech.stopAll();
        if (poseValid) {
            PoseStorage.save(lastX, lastY, lastHeading);
        }
    }

    private static double deadband(double v, double band) {
        return Math.abs(v) < band ? 0 : v;
    }
}
