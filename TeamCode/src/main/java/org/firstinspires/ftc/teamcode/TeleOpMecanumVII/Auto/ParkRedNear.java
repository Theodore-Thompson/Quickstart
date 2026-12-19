package org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HiveCalc.Alliance;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.AutoPoses;

/** Red alliance: start, drive to the near park spot (low on the wall). Poses are in AutoPoses. */
@Autonomous(name = "Park 1 - Red Near", group = "Rocket League", preselectTeleOp = "Mark VII - Rocket League")
public class ParkRedNear extends RocketAutoBase {

    @Override
    protected Alliance alliance() {
        return Alliance.RED;
    }

    @Override
    protected Command routine() {
        return sequential(
                label("driving to park"),
                drive(AutoPoses.startToParkNear(alliance())),
                label("parked")
        );
    }
}
