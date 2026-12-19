package org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HiveCalc.Alliance;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.AutoPoses;

/** Blue alliance: start, drive to the near park spot (low on the wall). Poses are in AutoPoses. */
@Autonomous(name = "Park 3 - Blue Near", group = "Rocket League", preselectTeleOp = "Mark VII - Rocket League")
public class ParkBlueNear extends RocketAutoBase {

    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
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
