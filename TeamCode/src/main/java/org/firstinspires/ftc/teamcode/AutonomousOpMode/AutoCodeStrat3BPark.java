package org.firstinspires.ftc.teamcode.AutonomousOpMode;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow ;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.PoseStorage;

@Autonomous(name = "Park Blue")
public class AutoCodeStrat3BPark extends OpMode{
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Command sequence() {
        return sequential(follow(follower, Paths.parkB()));
    }
    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(Paths.startBlue);
        follower.update();
    }
    public void start(){
        schedule(sequence());
    }
    @Override
    public void loop() {
        follower.update();
        PoseStorage.save(follower.pose().x(), follower.pose().y(), follower.pose().heading());
        Scheduler.execute();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.update();

    }
    @Override
    public void stop() {
        PoseStorage.save(follower.pose().x(), follower.pose().y(), follower.pose().heading());

    }
}
