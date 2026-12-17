package org.firstinspires.ftc.teamcode.TeleOpMode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Mark V - Rocket League style TeleOp (all controls on gamepad1, Logitech F310 in X mode)
 *
 * LEFT STICK .......... drive (field-centric)
 * RIGHT STICK X ....... rotate (ignored while Auto-Align is on)
 * RT (hold) ........... INTAKE  (intake in, transfer runs BACKWARDS)
 * LT (hold) ........... OUTTAKE (intake out, transfer backwards)
 * A  (hold) ........... FIRE    (intake + transfer same power, same direction, after charge-up)
 * B  (press) .......... shooter ON / OFF; pressing A also switches it on
 * Y  (press) .......... Auto-Align ON / OFF
 * X  (hold) ........... slow "powerslide" precision mode
 * RB / LB (press) ..... shooter RPM trim +/-  (D-pad left = clear trim)
 * D-pad DOWN .......... swap alliance target (Red <-> Blue)
 * D-pad UP ............ re-zero field-centric "forward" to where the robot faces now
 * D-pad RIGHT (hold) .. FEED TEST: runs intake + transfer forward, ignoring charge-up and aim
 * BACK ................ reset Pedro pose to the default start pose
 */
@TeleOp(name = "Mark V")
public class TeleOpMecanumV extends OpMode {

    // =====================================================================
    // HARDWARE
    // =====================================================================
    private DcMotor leftDriveB, leftDriveF, rightDriveB, rightDriveF;
    private DcMotor intake, transfer;
    private DcMotorEx shooter;

    private Follower follower;

    // =====================================================================
    // FIELD / ALLIANCE   (inches, Pedro coordinates)
    // =====================================================================
    private static final double RED_X = 58.0;
    private static final double RED_Y = 72.0;
    private static final double BLUE_X = 84.0;
    private static final double BLUE_Y = 72.0;

    /** Height of the Hive target above the floor, inches. */
    private static final double TARGET_Z = 64.0;

    /** Start pose used when no recent pose was handed over by Autonomous. */
    private static final double DEFAULT_START_X = 10.0;
    private static final double DEFAULT_START_Y = 10.0;
    private static final double DEFAULT_START_HEADING = 0.0;   // radians
    /** A saved pose older than this is ignored (milliseconds). */
    private static final long POSE_MAX_AGE_MS = 180_000L;

    /** Field heading (radians) that the driver considers "away from me". Tune per alliance. */
    private static final double RED_DRIVER_FORWARD = 0.0;
    private static final double BLUE_DRIVER_FORWARD = 0.0;

    /**
     * Angle (radians, CCW positive) from the robot's front to the direction the shooter fires.
     * Front = 0. Back = Math.PI. Left side = Math.PI / 2. Right side = -Math.PI / 2.
     */
    private static final double SHOOTER_HEADING_OFFSET = 0.0;

    private boolean redAlliance = true;
    private double targetX = RED_X;
    private double targetY = RED_Y;
    private String poseSource = "default";

    /** Offset set by D-pad UP so the driver can re-zero field-centric drive. */
    private double driveHeadingOffset = 0.0;

    // =====================================================================
    // DRIVE
    // =====================================================================
    private static final double STICK_DEADBAND = 0.05;
    private static final double SLOW_MODE_SCALE = 0.40;

    // =====================================================================
    // INTAKE / TRANSFER
    // =====================================================================
    private static final double INTAKE_POWER = 1.0;
    private static final double OUTTAKE_POWER = -1.0;
    /** Transfer direction while intaking / outtaking (negative = backwards, away from shooter). */
    private static final double TRANSFER_HOLD_POWER = -0.6;
    /** While firing, intake AND transfer both run at exactly this power, in the same direction. */
    private static final double FIRE_FEED_POWER = 1.0;
    private static final double TRIGGER_THRESHOLD = 0.15;

    // =====================================================================
    // SHOOTER BALLISTICS  (ball speed needed to hit the Hive from a given distance)
    // =====================================================================
    private static final double GRAVITY_IN_PER_S2 = 386.09;

    /** Exit angle ABOVE HORIZONTAL. Your flywheel is 20 deg from vertical, so 70 deg. */
    private static final double LAUNCH_ANGLE_DEG = 70.0;

    /** MEASURE: height of the ball's centre as it leaves the flywheel, floor to ball, inches. */
    private static final double SHOOTER_EXIT_HEIGHT_IN = 14.0;

    /** MEASURE: flywheel diameter, inches. */
    private static final double FLYWHEEL_DIAMETER_IN = 4.0;

    /**
     * TUNE: ball exit speed divided by the flywheel's surface speed. Typically 0.5 to 0.9.
     * Too many shots fall short  -> LOWER this (the wheel spins faster).
     * Too many shots fly long    -> RAISE this (the wheel spins slower).
     */
    private static final double LAUNCH_EFFICIENCY = 0.80;

    /** Closest distance (inches past the physical minimum) the formula is evaluated at. */
    private static final double MIN_DISTANCE_MARGIN_IN = 6.0;

    // =====================================================================
    // SHOOTER MOTOR (setVelocity + built-in velocity PIDF)
    // =====================================================================
    /** goBILDA 6000 RPM motor: 28 ticks per motor revolution (direct drive). */
    private static final double TICKS_PER_REV = 28.0;
    private static final double MOTOR_MAX_RPM = 6000.0;
    /** Never ask for more than this fraction of the motor's no-load speed. */
    private static final double MAX_COMMAND_FRACTION = 0.90;

    /** If you get the "ENCODER REVERSED" fault, change FORWARD to REVERSE (or back). */
    private static final DcMotor.Direction SHOOTER_DIRECTION = DcMotor.Direction.FORWARD;

    // F = 32767 / max ticks per second. P is a fraction of F. I and D start at zero.
    private static final double SHOOTER_P_FACTOR = 0.10;
    private static final double SHOOTER_I_FACTOR = 0.0;
    private static final double SHOOTER_D = 0.0;

    /** The commanded RPM climbs at most this fast, so it can't slam to full power. */
    private static final double RAMP_RPM_PER_SEC = 3000.0;

    /** Fault checks begin this long after the shooter switches on. */
    private static final double FAULT_GRACE_SEC = 1.0;

    /**
     * CHARGE-UP TIME: seconds the shooter must have been running before A is allowed to feed.
     * Tune from your farthest shooting spot.
     */
    private static final double CHARGE_UP_SEC = 1.5;

    /** If true and Auto-Align is on, A also waits until the robot is aimed. */
    private static final boolean REQUIRE_AIM_LOCK_TO_FIRE = false;

    private static final double RPM_TRIM_STEP = 50.0;
    private static final double RPM_TRIM_LIMIT = 500.0;

    private double shooterF, shooterP, shooterI, shooterD;
    private double maxCommandRpm;
    private double targetRPM = 0;
    private double commandedRPM = 0;
    private double actualRPM = 0;
    private double rpmTrim = 0;
    private boolean shooterEnabled = false;
    private String shooterFault = null;
    private double shooterOnSince = 0;
    private double chargeProgress = 0;

    // =====================================================================
    // AUTO-ALIGN (heading PID on the Pedro pose)
    // =====================================================================
    private static final double HEADING_KP = 1.2;
    private static final double HEADING_KD = 0.05;
    /** Minimum turn power while still off-target, to overcome wheel friction. */
    private static final double HEADING_KS = 0.08;
    private static final double MAX_ROTATION_POWER = 0.50;
    private static final double HEADING_DEADBAND = Math.toRadians(1.0);
    private static final double AIM_TOLERANCE = Math.toRadians(3.0);
    /** Moving the right stick past this cancels Auto-Align (safety override). */
    private static final double STICK_OVERRIDE = 0.5;

    private boolean autoAimEnabled = false;
    private boolean resetAimMemory = true;
    private double desiredHeading = 0;
    private double headingError = 0;
    private double lastHeadingError = 0;
    private double lastRuntime = 0;

    private double lastX = 0, lastY = 0, lastHeading = 0;

    // =====================================================================
    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        // Start pose: handed over by Autonomous if recent, otherwise the default.
        if (PoseStorage.hasRecent(POSE_MAX_AGE_MS)) {
            follower.setPose(new Pose(
                    PoseStorage.getX(), PoseStorage.getY(), PoseStorage.getHeading()));
            poseSource = "from last run (Auto)";
        } else {
            follower.setPose(new Pose(
                    DEFAULT_START_X, DEFAULT_START_Y, DEFAULT_START_HEADING));
            poseSource = "default start pose";
        }

        leftDriveB = hardwareMap.get(DcMotor.class, "left_drive_b");
        leftDriveF = hardwareMap.get(DcMotor.class, "left_drive_f");
        rightDriveB = hardwareMap.get(DcMotor.class, "right_drive_b");
        rightDriveF = hardwareMap.get(DcMotor.class, "right_drive_f");

        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        leftDriveF.setDirection(DcMotor.Direction.FORWARD);
        leftDriveB.setDirection(DcMotor.Direction.FORWARD);
        rightDriveF.setDirection(DcMotor.Direction.REVERSE);
        rightDriveB.setDirection(DcMotor.Direction.REVERSE);

        shooter.setDirection(SHOOTER_DIRECTION);
        shooter.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        // Fixed for the goBILDA 6000 RPM motor, NOT read from the Robot Configuration, so a wrong
        // motor type in the configuration cannot scale the velocity wrongly.
        double maxTps = TICKS_PER_REV * MOTOR_MAX_RPM / 60.0;
        shooterF = 32767.0 / maxTps;
        shooterP = SHOOTER_P_FACTOR * shooterF;
        shooterI = SHOOTER_I_FACTOR * shooterP;
        shooterD = SHOOTER_D;
        maxCommandRpm = MAX_COMMAND_FRACTION * MOTOR_MAX_RPM;
        shooter.setPIDFCoefficients(
                DcMotorEx.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(shooterP, shooterI, shooterD, shooterF));

        telemetry.addData("Status", "Initialized");
        telemetry.addData("Start pose", poseSource);
        telemetry.addData("Shooter PIDF", "P%.2f I%.3f D%.2f F%.2f",
                shooterP, shooterI, shooterD, shooterF);
        telemetry.addData("Config motor type ticks/rev (should be 28)",
                shooter.getMotorType().getTicksPerRev());
        telemetry.addData("Alliance", "RED (D-pad Down to swap)");
        telemetry.update();
    }

    @Override
    public void start() {
        resetRuntime();
        lastRuntime = getRuntime();
        lastHeadingError = 0;
        resetAimMemory = true;
    }

    // =====================================================================
    @Override
    public void loop() {
        // ---------- 1. LOCALISATION (Pedro Pathing) ----------
        // follower.update() must run EVERY loop: it polls the odometry/localizer and refreshes the
        // pose. Auto-align and the shooter distance both read this pose.
        follower.update();

        if (gamepad1.backWasPressed()) {
            follower.setPose(new Pose(
                    DEFAULT_START_X, DEFAULT_START_Y, DEFAULT_START_HEADING));
            driveHeadingOffset = 0;
            resetAimMemory = true;
            poseSource = "reset by BACK button";
        }

        Pose pose = follower.pose();
        double robotX = pose.x();
        double robotY = pose.y();
        double robotHeading = pose.heading();   // radians, CCW positive
        lastX = robotX;
        lastY = robotY;
        lastHeading = robotHeading;
        PoseStorage.save(robotX, robotY, robotHeading);

        // ---------- 2. TIMING ----------
        double now = getRuntime();
        double dt = now - lastRuntime;
        lastRuntime = now;
        if (dt <= 0.001) {
            dt = 0.02;
        }

        // ---------- 3. BUTTON EVENTS ----------
        if (gamepad1.dpadDownWasPressed()) {
            redAlliance = !redAlliance;
            targetX = redAlliance ? RED_X : BLUE_X;
            targetY = redAlliance ? RED_Y : BLUE_Y;
            resetAimMemory = true;
        }
        if (gamepad1.dpadUpWasPressed()) {
            // After this press, the way the robot currently faces counts as "forward".
            driveHeadingOffset = normalizeAngle(robotHeading
                    - (redAlliance ? RED_DRIVER_FORWARD : BLUE_DRIVER_FORWARD));
        }
        if (gamepad1.yWasPressed()) {
            autoAimEnabled = !autoAimEnabled;
            resetAimMemory = true;
        }
        if (gamepad1.bWasPressed()) {
            setShooter(!shooterEnabled, now);
        }
        // Pressing A with the shooter off also switches it on, so the charge-up starts at once.
        if (gamepad1.aWasPressed() && !shooterEnabled) {
            setShooter(true, now);
        }
        if (gamepad1.rightBumperWasPressed()) {
            rpmTrim = Math.min(rpmTrim + RPM_TRIM_STEP, RPM_TRIM_LIMIT);
        }
        if (gamepad1.leftBumperWasPressed()) {
            rpmTrim = Math.max(rpmTrim - RPM_TRIM_STEP, -RPM_TRIM_LIMIT);
        }
        if (gamepad1.dpadLeftWasPressed()) {
            rpmTrim = 0;
        }

        // Safety override: big right-stick input cancels auto-align.
        if (autoAimEnabled && Math.abs(gamepad1.right_stick_x) > STICK_OVERRIDE) {
            autoAimEnabled = false;
        }

        // ---------- 4. HIVE GEOMETRY (from the Pedro pose) ----------
        double deltaX = targetX - robotX;
        double deltaY = targetY - robotY;
        double distance = Math.hypot(deltaX, deltaY);

        // Heading the ROBOT must have so that the SHOOTER points at the Hive.
        desiredHeading = normalizeAngle(Math.atan2(deltaY, deltaX) - SHOOTER_HEADING_OFFSET);
        headingError = normalizeAngle(desiredHeading - robotHeading);

        // ---------- 5. HEADING PID ----------
        double rotationCommand;   // positive = clockwise (matches mecanum formula below)
        if (autoAimEnabled) {
            if (resetAimMemory) {
                lastHeadingError = headingError;   // no derivative spike on the first loop
            }
            double derivative = (headingError - lastHeadingError) / dt;
            double pid;
            if (Math.abs(headingError) < HEADING_DEADBAND) {
                pid = 0;
            } else {
                pid = HEADING_KP * headingError + HEADING_KD * derivative
                        + Math.signum(headingError) * HEADING_KS;
            }
            pid = Range.clip(pid, -MAX_ROTATION_POWER, MAX_ROTATION_POWER);
            // Positive heading error = need to turn CCW; the mixer wants CW positive.
            rotationCommand = -pid;
            lastHeadingError = headingError;
        } else {
            rotationCommand = applyDeadband(gamepad1.right_stick_x);
            lastHeadingError = headingError;
        }
        resetAimMemory = false;
        boolean aimed = Math.abs(headingError) < AIM_TOLERANCE;

        // ---------- 6. FIELD-CENTRIC DRIVE ----------
        double stickRight = applyDeadband(gamepad1.left_stick_x);
        double stickForward = applyDeadband(-gamepad1.left_stick_y);

        double driverForward = redAlliance ? RED_DRIVER_FORWARD : BLUE_DRIVER_FORWARD;
        // theta = angle of the robot measured from the driver's "forward" direction.
        double theta = normalizeAngle(robotHeading - driverForward - driveHeadingOffset);

        double robotStrafe = stickRight * Math.cos(theta) + stickForward * Math.sin(theta);
        double robotForward = -stickRight * Math.sin(theta) + stickForward * Math.cos(theta);

        double driveScale = gamepad1.x ? SLOW_MODE_SCALE : 1.0;
        robotStrafe *= driveScale;
        robotForward *= driveScale;
        double turn = rotationCommand * (autoAimEnabled ? 1.0 : driveScale);

        double lf = robotForward + robotStrafe + turn;
        double lb = robotForward - robotStrafe + turn;
        double rf = robotForward - robotStrafe - turn;
        double rb = robotForward + robotStrafe - turn;

        double max = Math.max(1.0,
                Math.max(Math.max(Math.abs(lf), Math.abs(lb)),
                        Math.max(Math.abs(rf), Math.abs(rb))));
        leftDriveF.setPower(lf / max);
        leftDriveB.setPower(lb / max);
        rightDriveF.setPower(rf / max);
        rightDriveB.setPower(rb / max);

        // ---------- 7. SHOOTER: ballistic RPM from distance, then setVelocity ----------
        double minDistance = minFeasibleDistance();
        boolean shotFeasible = distance >= minDistance + MIN_DISTANCE_MARGIN_IN;
        double evalDistance = Math.max(distance, minDistance + MIN_DISTANCE_MARGIN_IN);

        double ballSpeed = requiredBallSpeed(evalDistance);                  // inches / second
        double wheelRpm = ballSpeed / (LAUNCH_EFFICIENCY * Math.PI * FLYWHEEL_DIAMETER_IN) * 60.0;
        targetRPM = Range.clip(wheelRpm + rpmTrim, 0, maxCommandRpm);

        // Is the ball coming DOWN when it reaches the Hive? (apex must be before the Hive.)
        double theta70 = Math.toRadians(LAUNCH_ANGLE_DEG);
        double apexDistance = ballSpeed * ballSpeed * Math.sin(theta70) * Math.cos(theta70)
                / GRAVITY_IN_PER_S2;
        boolean descending = evalDistance >= apexDistance;

        actualRPM = shooter.getVelocity() * 60.0 / TICKS_PER_REV;

        if (shooterEnabled) {
            // Ramp the commanded speed toward the target; never jump straight to it.
            double step = RAMP_RPM_PER_SEC * dt;
            if (commandedRPM < targetRPM) {
                commandedRPM = Math.min(targetRPM, commandedRPM + step);
            } else {
                commandedRPM = Math.max(targetRPM, commandedRPM - step);
            }
            shooter.setVelocity(commandedRPM * TICKS_PER_REV / 60.0);
            chargeProgress = Range.clip((now - shooterOnSince) / CHARGE_UP_SEC, 0.0, 1.0);

            // Self-checks: catch the problems that make a velocity loop run away.
            if (now - shooterOnSince > FAULT_GRACE_SEC && commandedRPM > 300) {
                if (actualRPM < -150) {
                    shooterFault = "ENCODER REVERSED: flip SHOOTER_DIRECTION";
                } else if (actualRPM > MOTOR_MAX_RPM * 1.15) {
                    shooterFault = "OVERSPEED: check ticks/rev and motor type";
                } else if (Math.abs(actualRPM) < 0.1 * commandedRPM) {
                    shooterFault = "NO ENCODER MOVEMENT: check encoder cable and motor name";
                }
                if (shooterFault != null) {
                    shooterEnabled = false;
                }
            }
        }
        if (!shooterEnabled) {
            // Let the flywheel coast down (no active braking).
            shooter.setPower(0);
            chargeProgress = 0;
            commandedRPM = Math.max(0, actualRPM);   // so the next spin-up starts from here
        }
        boolean charged = shooterEnabled && chargeProgress >= 1.0;

        // ---------- 8. INTAKE + TRANSFER ----------
        boolean intaking = gamepad1.right_trigger > TRIGGER_THRESHOLD;
        boolean outtaking = gamepad1.left_trigger > TRIGGER_THRESHOLD;
        boolean fireRequested = gamepad1.a;
        boolean feedTest = gamepad1.dpad_right;
        boolean aimOk = !REQUIRE_AIM_LOCK_TO_FIRE || !autoAimEnabled || aimed;
        boolean firing = feedTest || (fireRequested && charged && aimOk);

        double intakePower;
        double transferPower;
        if (firing) {
            // SHOOT: intake and transfer run at the SAME power in the SAME direction.
            intakePower = FIRE_FEED_POWER;
            transferPower = FIRE_FEED_POWER;
        } else if (outtaking) {
            intakePower = OUTTAKE_POWER;
            transferPower = TRANSFER_HOLD_POWER;
        } else if (intaking) {
            intakePower = INTAKE_POWER;
            transferPower = TRANSFER_HOLD_POWER;   // transfer runs BACKWARDS while intaking
        } else {
            intakePower = 0;
            transferPower = 0;
        }
        intake.setPower(intakePower);
        transfer.setPower(transferPower);

        // ---------- 9. TELEMETRY ----------
        telemetry.addData("Alliance", redAlliance ? "RED" : "BLUE");
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg  (%s)",
                robotX, robotY, Math.toDegrees(robotHeading), poseSource);
        telemetry.addData("Auto-Align", autoAimEnabled ? (aimed ? "ON - LOCKED" : "ON - turning") : "OFF");
        telemetry.addData("Aim", "want %.1f deg, have %.1f deg, error %.1f deg",
                Math.toDegrees(desiredHeading), Math.toDegrees(robotHeading),
                Math.toDegrees(headingError));
        telemetry.addData("Distance to Hive (in)", "%.1f", distance);
        telemetry.addData("Shot", "%s, ball %.0f in/s, %s",
                shotFeasible ? "reachable" : "TOO CLOSE (min " + String.format("%.0f", minDistance + MIN_DISTANCE_MARGIN_IN) + " in)",
                ballSpeed, descending ? "descending at Hive" : "still rising at Hive");
        if (shooterFault != null) {
            telemetry.addData("SHOOTER FAULT", shooterFault);
        }
        telemetry.addData("Shooter", !shooterEnabled ? "OFF"
                : (charged ? "CHARGED" : String.format("CHARGING %.0f%%", chargeProgress * 100)));
        telemetry.addData("Shooter RPM", "target %.0f / cmd %.0f / actual %.0f (trim %+.0f)",
                targetRPM, commandedRPM, actualRPM, rpmTrim);
        String fireStatus;
        if (feedTest) {
            fireStatus = "FEED TEST (bypasses charge-up and aim)";
        } else if (firing) {
            fireStatus = "YES - intake + transfer feeding";
        } else if (!fireRequested) {
            fireStatus = "no";
        } else if (!charged) {
            fireStatus = "held back: charging";
        } else {
            fireStatus = "held back: aiming";
        }
        telemetry.addData("Firing", fireStatus);
        telemetry.addData("Feed power", "intake %.2f / transfer %.2f", intakePower, transferPower);
        telemetry.update();
    }

    @Override
    public void stop() {
        leftDriveF.setPower(0);
        leftDriveB.setPower(0);
        rightDriveF.setPower(0);
        rightDriveB.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);
        shooter.setPower(0);
        PoseStorage.save(lastX, lastY, lastHeading);
    }

    // =====================================================================
    // HELPERS
    // =====================================================================

    /** Switches the shooter on/off. Turning it on restarts the charge-up timer and clears faults. */
    private void setShooter(boolean on, double now) {
        if (on && !shooterEnabled) {
            shooterOnSince = now;
            shooterFault = null;
        }
        shooterEnabled = on;
    }

    /**
     * Closest horizontal distance at which the ball can reach TARGET_Z at the fixed launch angle.
     * Closer than this, no flywheel speed works, because the ball cannot climb steeply enough.
     */
    private double minFeasibleDistance() {
        double rise = TARGET_Z - SHOOTER_EXIT_HEIGHT_IN;
        return rise / Math.tan(Math.toRadians(LAUNCH_ANGLE_DEG));
    }

    /**
     * Ball exit speed (inches per second) so that, launched at LAUNCH_ANGLE_DEG from
     * SHOOTER_EXIT_HEIGHT_IN, the path passes through height TARGET_Z at horizontal distance d:
     *
     *     v^2 = g d^2 / ( 2 cos^2(a) ( d tan(a) - (TARGET_Z - exitHeight) ) )
     */
    private double requiredBallSpeed(double d) {
        double a = Math.toRadians(LAUNCH_ANGLE_DEG);
        double cos = Math.cos(a);
        double denom = 2.0 * cos * cos
                * (d * Math.tan(a) - (TARGET_Z - SHOOTER_EXIT_HEIGHT_IN));
        if (denom <= 1e-6) {
            return 0;
        }
        return Math.sqrt(GRAVITY_IN_PER_S2 * d * d / denom);
    }

    private static double applyDeadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }

    /** Wraps an angle to (-PI, PI]. */
    private static double normalizeAngle(double a) {
        while (a > Math.PI) {
            a -= 2 * Math.PI;
        }
        while (a <= -Math.PI) {
            a += 2 * Math.PI;
        }
        return a;
    }
}