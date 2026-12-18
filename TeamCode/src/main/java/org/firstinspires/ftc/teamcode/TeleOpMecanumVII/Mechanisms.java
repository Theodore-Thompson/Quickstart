package org.firstinspires.ftc.teamcode.TeleOpMecanumVII;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

/**
 * Intake, transfer and shooter, shared by the Rocket League TeleOp and the Rocket League autos.
 *
 * Motor names match Mark VI: "intake", "transfer", "shooter".
 *
 * Power SIGNS follow Mark VI and AutoCodeStrat1:
 *   intake NEGATIVE  = pulls pollen IN
 *   transfer POSITIVE = pushes pollen UP into the flywheel
 * If a mechanism runs the wrong way on the robot, flip the sign of its constant below.
 *
 * Shooter speed comes from the ballistic formula that Mark V used (70 deg launch angle, 4 in
 * flywheel), because HiveCalc.calculateRPM() uses 20 deg and returns 0 anywhere on the field.
 */
public class Mechanisms {

    // =====================================================================
    // INTAKE / TRANSFER POWERS
    // =====================================================================
    /** Intake pulling pollen in (AutoCodeStrat1 uses -0.667). */
    public static final double INTAKE_IN_POWER = -0.67;
    /** Transfer pushing pollen toward the flywheel (AutoCodeStrat1 uses +0.667). */
    public static final double TRANSFER_FEED_POWER = 0.67;
    /** While FIRING, Mark VI runs intake -0.6 and transfer +0.6. */
    public static final double FIRE_INTAKE_POWER = -0.60;
    public static final double FIRE_TRANSFER_POWER = 0.60;

    // =====================================================================
    // SHOOTER BALLISTICS (same model as Mark V)
    // =====================================================================
    private static final double GRAVITY_IN_PER_S2 = 386.09;
    /** Exit angle ABOVE HORIZONTAL. Flywheel is 20 deg from vertical, so 70 deg. */
    public static final double LAUNCH_ANGLE_DEG = 70.0;
    /** MEASURE: ball centre height as it leaves the flywheel, inches. */
    public static final double SHOOTER_EXIT_HEIGHT_IN = 14.0;
    /** MEASURE: flywheel diameter, inches. */
    public static final double FLYWHEEL_DIAMETER_IN = 4.0;
    /** TUNE: shots short -> lower this. Shots long -> raise this. */
    public static final double LAUNCH_EFFICIENCY = 0.80;
    /** Closest distance (past the physical minimum) the formula is evaluated at. */
    public static final double MIN_DISTANCE_MARGIN_IN = 6.0;
    /** Hive target height, from HiveCalc. */
    private static final double TARGET_Z = 64.0;

    // =====================================================================
    // SHOOTER MOTOR
    // =====================================================================
    /** goBILDA 6000 RPM motor: 28 ticks per motor revolution (as in Mark V). */
    public static final double TICKS_PER_REV = 28.0;
    public static final double MOTOR_MAX_RPM = 6000.0;
    private static final double MAX_COMMAND_FRACTION = 0.90;
    /** If telemetry shows "ENCODER REVERSED", change FORWARD to REVERSE. */
    private static final DcMotor.Direction SHOOTER_DIRECTION = DcMotor.Direction.FORWARD;
    private static final double SHOOTER_P_FACTOR = 0.10;
    private static final double RAMP_RPM_PER_SEC = 3000.0;
    private static final double FAULT_GRACE_SEC = 1.0;
    /** Ready to fire when actual RPM is within this fraction of target (Mark VI rpmOffset). */
    public static final double RPM_TOLERANCE = 0.04;
    /** Ready to fire anyway after the shooter has been on this long. */
    public static final double CHARGE_UP_SEC = 1.5;

    // =====================================================================
    private final DcMotor intake;
    private final DcMotor transfer;
    private final DcMotorEx shooter;

    private final double maxCommandRpm;

    private boolean shooterEnabled = false;
    private double shooterOnSince = 0;
    private double lastUpdate = -1;
    private double targetRPM = 0;
    private double commandedRPM = 0;
    private double actualRPM = 0;
    private double rpmTrim = 0;
    private double fixedRPM = 0;
    private String fault = null;
    private double lastNow = 0;

    private double intakePower = 0;
    private double transferPower = 0;

    public Mechanisms(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter.setDirection(SHOOTER_DIRECTION);
        shooter.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        double maxTps = TICKS_PER_REV * MOTOR_MAX_RPM / 60.0;
        double f = 32767.0 / maxTps;
        double p = SHOOTER_P_FACTOR * f;
        shooter.setPIDFCoefficients(DcMotorEx.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(p, 0, 0, f));
        maxCommandRpm = MAX_COMMAND_FRACTION * MOTOR_MAX_RPM;

        stopAll();
    }

    // ---------------------------------------------------------------------
    // Intake / transfer
    // ---------------------------------------------------------------------

    /** Collect pollen. Transfer also loads unless the flywheel is spinning (so nothing fires by accident). */
    public void intakeIn() {
        setFeed(INTAKE_IN_POWER, shooterEnabled ? 0.0 : TRANSFER_FEED_POWER);
    }

    /** Spit pollen back out. */
    public void outtake() {
        setFeed(-INTAKE_IN_POWER, -TRANSFER_FEED_POWER);
    }

    /** Push pollen into the flywheel. */
    public void fire() {
        setFeed(FIRE_INTAKE_POWER, FIRE_TRANSFER_POWER);
    }

    public void stopFeed() {
        setFeed(0, 0);
    }

    public void setFeed(double intakePower, double transferPower) {
        this.intakePower = intakePower;
        this.transferPower = transferPower;
        intake.setPower(intakePower);
        transfer.setPower(transferPower);
    }

    // ---------------------------------------------------------------------
    // Shooter
    // ---------------------------------------------------------------------

    public void shooterOn(double now) {
        if (!shooterEnabled) {
            shooterOnSince = now;
            fault = null;
        }
        shooterEnabled = true;
    }

    public void shooterOff() {
        shooterEnabled = false;
    }

    public void toggleShooter(double now) {
        if (shooterEnabled) {
            shooterOff();
        } else {
            shooterOn(now);
        }
    }

    /** Use a fixed RPM instead of the distance formula. 0 = use the formula. */
    public void setFixedRPM(double rpm) {
        fixedRPM = rpm;
    }

    public void addTrim(double delta, double limit) {
        rpmTrim = Range.clip(rpmTrim + delta, -limit, limit);
    }

    public void clearTrim() {
        rpmTrim = 0;
    }

    /** Call EVERY loop with the distance to the Hive (inches) and getRuntime(). */
    public void update(double distanceToHive, double now) {
        double dt = lastUpdate < 0 ? 0.02 : now - lastUpdate;
        lastUpdate = now;
        if (dt <= 0.001) {
            dt = 0.02;
        }

        double base = fixedRPM > 0 ? fixedRPM : rpmForDistance(distanceToHive);
        targetRPM = Range.clip(base + rpmTrim, 0, maxCommandRpm);
        actualRPM = shooter.getVelocity() * 60.0 / TICKS_PER_REV;

        if (shooterEnabled) {
            double step = RAMP_RPM_PER_SEC * dt;
            if (commandedRPM < targetRPM) {
                commandedRPM = Math.min(targetRPM, commandedRPM + step);
            } else {
                commandedRPM = Math.max(targetRPM, commandedRPM - step);
            }
            shooter.setVelocity(commandedRPM * TICKS_PER_REV / 60.0);

            if (now - shooterOnSince > FAULT_GRACE_SEC && commandedRPM > 300) {
                if (actualRPM < -150) {
                    fault = "ENCODER REVERSED: flip SHOOTER_DIRECTION in Mechanisms";
                } else if (actualRPM > MOTOR_MAX_RPM * 1.15) {
                    fault = "OVERSPEED: check TICKS_PER_REV and motor type";
                } else if (Math.abs(actualRPM) < 0.1 * commandedRPM) {
                    fault = "NO ENCODER MOVEMENT: check encoder cable";
                }
                if (fault != null) {
                    shooterEnabled = false;
                }
            }
        }
        if (!shooterEnabled) {
            shooter.setPower(0);
            commandedRPM = Math.max(0, actualRPM);
        }
        lastNow = now;
    }

    /** True when the flywheel is close enough to target speed, or has charged long enough. */
    public boolean ready() {
        if (!shooterEnabled || targetRPM <= 0) {
            return false;
        }
        boolean atSpeed = Math.abs(actualRPM - targetRPM) <= targetRPM * RPM_TOLERANCE;
        boolean charged = lastNow - shooterOnSince >= CHARGE_UP_SEC;
        return atSpeed || charged;
    }

    public boolean shooterEnabled() { return shooterEnabled; }
    public double targetRPM() { return targetRPM; }
    public double actualRPM() { return actualRPM; }
    public double rpmTrim() { return rpmTrim; }
    public String fault() { return fault; }
    public double intakePower() { return intakePower; }
    public double transferPower() { return transferPower; }

    public void stopAll() {
        shooterEnabled = false;
        setFeed(0, 0);
        shooter.setPower(0);
    }

    // ---------------------------------------------------------------------
    // Ballistics
    // ---------------------------------------------------------------------

    /** Closest distance the ball can still reach the Hive at the fixed launch angle. */
    public static double minFeasibleDistance() {
        return (TARGET_Z - SHOOTER_EXIT_HEIGHT_IN) / Math.tan(Math.toRadians(LAUNCH_ANGLE_DEG));
    }

    /** Flywheel RPM needed to hit the Hive from this horizontal distance (inches). */
    public static double rpmForDistance(double distance) {
        double d = Math.max(distance, minFeasibleDistance() + MIN_DISTANCE_MARGIN_IN);
        double a = Math.toRadians(LAUNCH_ANGLE_DEG);
        double cos = Math.cos(a);
        double denom = 2.0 * cos * cos * (d * Math.tan(a) - (TARGET_Z - SHOOTER_EXIT_HEIGHT_IN));
        if (denom <= 1e-6) {
            return 0;
        }
        double ballSpeed = Math.sqrt(GRAVITY_IN_PER_S2 * d * d / denom);
        return ballSpeed / (LAUNCH_EFFICIENCY * Math.PI * FLYWHEEL_DIAMETER_IN) * 60.0;
    }
}
