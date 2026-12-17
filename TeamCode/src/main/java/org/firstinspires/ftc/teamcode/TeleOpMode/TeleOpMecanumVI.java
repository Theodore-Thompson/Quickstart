package org.firstinspires.ftc.teamcode.TeleOpMode;

import static com.pedropathing.utils.Utils.clamp;
import static org.firstinspires.ftc.teamcode.HiveCalc.normalizeAngle;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Mark V")
public class TeleOpMecanumVI extends OpMode {


    //Motors
    private DcMotor leftDriveB;
    private DcMotor leftDriveF;
    private DcMotor rightDriveB;
    private DcMotor rightDriveF;

    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx shooter;

    private Follower follower;

    //Positional Inputs for Hives for AutoAlign

    private static final double RED_X = 58.0;
    private static final double RED_Y = 72.0;

    private static final double BLUE_X = 84.0;
    private static final double BLUE_Y = 72.0;

    private static final double TARGET_Z = 64.0;

    private enum Alliance {
        RED,
        BLUE
    }


    //Settings for Shooter - PID Necessary for both AutoAlign and ShooterRPM

    private final double[] calibrationDistances = {
            24, 36, 48, 60, 72
    };

    private double ticksPerRev;

    private double targetRPM = 0;
    private double targetTPS = 0;
    private double actualRPM = 0;

    private boolean shooterEnabled = false;

    //AutoAlign and PID Initialization - Not Complete

    private boolean autoAimEnabled = false;

    private double holdX;
    private double holdY;

    private double desiredHeading;
    private double headingError;

    private double positionError;



    private static final double HEADING_KP = 0.8;
    private static final double HEADING_KD = 0.02;

    private static final double POSITION_KP = 0.06;
    private static final double POSITION_KD = 0.002;

    private static final double MAX_POSITION_POWER = 0.30;
    private static final double MAX_ROTATION_POWER = 0.45;

    private double lastHeadingError = 0;

    private double lastXError = 0;
    private double lastYError = 0;

    private double lastRuntime = 0;
    private double targetX;
    private double targetY;






    @Override
    public void init() {

        follower = Constants.create(hardwareMap);

        //SetPose must be set to the final value from the AutoAlign

        follower.setPose(new Pose(10, 10, 0));

        // Drive motors.

        leftDriveB = hardwareMap.get(
                DcMotor.class, "left_drive_b");

        leftDriveF = hardwareMap.get(
                DcMotor.class, "left_drive_f");

        rightDriveB = hardwareMap.get(
                DcMotor.class, "right_drive_b");

        rightDriveF = hardwareMap.get(
                DcMotor.class, "right_drive_f");

        // Mechanisms.

        intake = hardwareMap.get(
                DcMotor.class, "intake");

        transfer = hardwareMap.get(
                DcMotor.class, "transfer");

        shooter = hardwareMap.get(
                DcMotorEx.class, "shooter");

        leftDriveF.setDirection(DcMotor.Direction.FORWARD);
        leftDriveB.setDirection(DcMotor.Direction.FORWARD);

        rightDriveF.setDirection(DcMotor.Direction.REVERSE);
        rightDriveB.setDirection(DcMotor.Direction.REVERSE);

        // Shooter encoder.

        shooter.setMode(
                DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);

        shooter.setMode(
                DcMotorEx.RunMode.RUN_USING_ENCODER);

        shooter.setZeroPowerBehavior(
                DcMotorEx.ZeroPowerBehavior.FLOAT);

        ticksPerRev = shooter.getMotorType().getTicksPerRev();

        telemetry.addData("Status", "Initialized");
        telemetry.addData("OpMode", "TeleOp Mecanum IV");

        telemetry.addData("Encoder Ticks/Rev", ticksPerRev);

        telemetry.addData("Alliance", Alliance.RED); // Change on Competition Day depending on alliance, or create two seperate OpModes. For now will be set to the Red

        telemetry.update();



    }
    public void start() {

        resetRuntime();

        lastRuntime = getRuntime();

        lastHeadingError = 0;
        lastXError = 0;
        lastYError = 0;

    }



    @Override
    public void loop() {
        //PedroPathing Localisation

        follower.localizer.update();

        Pose pose = follower.pose();

        double robotX = pose.x();
        double robotY = pose.y();

        double robotHeading = pose.heading();

        //Alliance Choice

        boolean currentAlignment = false;

        if(gamepad1.dpadDownWasPressed()){
            if(targetX == RED_X){
                targetX = BLUE_X;
                targetY = BLUE_Y;
            }
            else if (targetX == BLUE_X){
                targetX = RED_X;
                targetY = RED_Y;
            }
            else{
                targetX = RED_X;
                targetY = RED_Y;
            }
        }

        if(targetX == RED_X){
            currentAlignment = false;
        } else{
            currentAlignment = true;
        }

        //Hive Distance Calculation
        double deltaX = targetX - robotX;
        double deltaY = targetY - robotY;

        double distance = Math.hypot(deltaX, deltaY);

        //Hive Heading Calculation
        desiredHeading = Math.atan2(deltaY, deltaX);

        headingError = normalizeAngle(
                desiredHeading - robotHeading);

        //Current Loop Timing

        double currentRuntime = getRuntime();

        double dt = currentRuntime - lastRuntime;

        if (dt <= 0.001) {
            dt = 0.02;
        }

        //AutoAlign Values and Selection

        boolean autoAlignActive = false;
        if(gamepad1.yWasPressed() && autoAlignActive == false){
            autoAimEnabled = true;
            if(autoAimEnabled){
                holdX = robotX;
                holdY = robotY;

                lastXError = 0;
                lastYError = 0;
                lastHeadingError = 0;

            }

        }else if (gamepad1.yWasPressed()){
            autoAimEnabled = false;
            if(autoAimEnabled == false){

            }
        }




        double fieldX;
        double fieldY;

        double rotationCommand;

        double xError = holdX - robotX;
        double yError = holdY - robotY;

        positionError = Math.hypot(xError, yError);

        if (autoAimEnabled) {

            double xDerivative =
                    (xError - lastXError) / dt;

            double yDerivative =
                    (yError - lastYError) / dt;

            double xPower =
                    POSITION_KP * xError
                            + POSITION_KD * xDerivative;

            double yPower =
                    POSITION_KP * yError
                            + POSITION_KD * yDerivative;

            fieldX = clamp(
                    xPower,
                    -MAX_POSITION_POWER,
                    MAX_POSITION_POWER);

            fieldY = clamp(
                    yPower,
                    -MAX_POSITION_POWER,
                    MAX_POSITION_POWER);

            lastXError = xError;
            lastYError = yError;

        } else {

            fieldX = gamepad1.left_stick_x;
            fieldY = -gamepad1.left_stick_y;

            lastXError = 0;
            lastYError = 0;







        }


    }}