package org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HiveCalc.Alliance;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Auto.RocketAutoBase;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.AutoPoses;

/**
 * Blue single cycle around the Hive:
 *   1. drive to the shooting spot (shooter spins up on the way), shoot the preload
 *   2. drive to the pickup corner with the intake running, collect
 *   3. drive back to the shooting spot, shoot
 *   4. park at the near park spot
 * Poses are in AutoPoses, timings in RocketAutoBase.
 */
@Autonomous(name = "Single Cycle - Blue", group = "Rocket League", preselectTeleOp = "Mark VII - Rocket League")
public class SingleCycleBlue extends RocketAutoBase {

    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Command routine() {
        Alliance a = alliance();
        return sequential(
                // 1. Preload
                label("to shooting spot"),
                spinUp(),
                drive(AutoPoses.startToScore(a)),
                shoot(),

                // 2. Collect
                label("to pickup, intake on"),
                intakeOn(),
                drive(AutoPoses.scoreToPickup(a)),
                label("collecting"),
                pause(COLLECT_MS),
                intakeOff(),

                // 3. Score the collected pollen
                label("back to shooting spot"),
                spinUp(),
                drive(AutoPoses.pickupToScore(a)),
                shoot(),

                // 4. Park
                label("to park"),
                drive(AutoPoses.scoreToParkNear(a)),
                label("done - parked")
        );
    }
}
