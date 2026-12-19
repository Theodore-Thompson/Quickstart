package org.firstinspires.ftc.teamcode.TeleOpMecanumVII.Auto;

import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.HiveCalc.Alliance;
import org.firstinspires.ftc.teamcode.TeleOpMecanumVII.AutoPoses;

/** Blue alliance: start, curve wide of the Hive to the far park spot (high on the wall). Poses are in AutoPoses. */
@Autonomous(name = "Park 4 - Blue Far", group = "Rocket League", preselectTeleOp = "Mark VII - Rocket League")
public class ParkBlueFar extends RocketAutoBase {

    @Override
    protected Alliance alliance() {
        return Alliance.BLUE;
    }

    @Override
    protected Command routine() {
        return sequential(
                label("driving to park"),
                drive(AutoPoses.startToParkFar(alliance())),
                label("parked")
        );
    }
}
