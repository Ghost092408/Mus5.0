package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.commands.Suck;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LopataSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "SoloFullFărăCameră", group = "Autonomous")
public class SoloFullFărăCameră extends LinearOpMode {
    private Follower follower;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private LocalisationSubsystem localisation;
    private LopataSubsystem lopata;

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(54.5, 9.97, 90);
    private final Pose mergLansezPreload = poseFactory.of(54.5194, 19.9253, 89.8883);
    private final Pose luamGardenStart = poseFactory.of(54.5194, 19.9253, 180);
    private final Pose luamGarden = poseFactory.of(12.9298, 8.2486, 180);
    private final Pose luamGardenControl1 = poseFactory.of(45.04, 8.6212, 0);
    private final Pose mergLansezGarden = poseFactory.of(44.2706, 119.5169, 90);
    private final Pose mergLansezGardenControl1 = poseFactory.of(17.2631, 26.6559, 0);
    private final Pose mergLansezGardenControl2 = poseFactory.of(25.3542, 104.4484, 0);
    private final Pose mergLansezGardenSegment1Start = poseFactory.of(44.2706, 119.5169, -180);
    private final Pose mergLansezGardenSegment1End = poseFactory.of(44.2706, 119.5169, -180);
    private final Pose mergLansezGardenSegment2Start = poseFactory.of(44.2706, 119.5169, 180);
    private final Pose mergLansezGardenSegment2End = poseFactory.of(44.2706, 119.5169, 90);
    private final Pose iauFloareSiOLansezDupaDinAcelasiPunct = poseFactory.of(44.26, 125.3957, 90.1034);
    private final Pose verificDacaAmDatTiltStart = poseFactory.of(44.26, 125.3957, 90);
    private final Pose verificDacaAmDatTilt = poseFactory.of(50.7041, 119.2892, 90);
    private final Pose verificDacaAmDatTiltControl1 = poseFactory.of(52.5022, 120.9369, 0);
    private final Pose luareDinFloareStart = poseFactory.of(50.7041, 119.2892, 180);
    private final Pose luareDinFloare = poseFactory.of(18.8694, 49.7773, 180);
    private final Pose luareDinFloareControl1 = poseFactory.of(20.2071, 127.0463, 0);
    private final Pose luareDinFloareControl2 = poseFactory.of(44.4571, 45.6174, 0);
    private final Pose aruncareDinFloareStart = poseFactory.of(18.8694, 49.7773, 180);
    private final Pose aruncareDinFloare = poseFactory.of(53.9416, 21.0571, 180);
    private final Pose parkStart = poseFactory.of(53.9416, 21.0571, 0);
    private final Pose park = poseFactory.of(10.9088, 93.8117, 0);
    private final Pose parkControl1 = poseFactory.of(42.0582, 33.3343, 0);
    private final Pose parkControl2 = poseFactory.of(11.5784, 52.6764, 0);
    private static final long LAUNCH_TIME_MS = 3000;

    private Command ivy(com.seattlesolvers.solverslib.command.Command command) {
        return Command.build()
                .setStart(command::initialize)
                .setExecute(command::execute)
                .setDone(command::isFinished)
                .setEnd(endCondition -> command.end(!command.isFinished()));
    }

    public Command timedLaunch() {
        return deadline(
                waitMs(LAUNCH_TIME_MS),
                ivy(new Launch(turret, intake, localisation))
        );
    }

    public Command autoRoutine() {
        return sequential(
                deadline(
                        waitMs(1000),
                        ivy(new Suck(intake))
                ),
                follow(follower, mergLansezPreload()),
                timedLaunch(), //aruncare preload
                deadline(
                follow(follower, luamGarden()),  //ia din garden
                ivy(new Suck(intake))
                ),
                follow(follower, mergLansezGarden()),// merge sa ia lanseze garden
                timedLaunch(),  //lanseaza bilele din garden
                follow(follower, iauFloareSiOLansezDupaDinAcelasiPunct()),    //se duce sa ia din floare
                deadline(
                        waitMs(1600),
                        ivy(new Suck(intake))  //ia din floare timp de 1,6sec
                ),
                timedLaunch(),  //arunca bilele din floare
                follow(follower, verificDacaAmDatTilt()),
                follow(follower, luareDinFloare()), //se duce sa ia din cealalta floare
                deadline(
                        waitMs(1600),
                        ivy(new Suck(intake)) //ia din floare
                ),
                follow(follower, aruncareDinFloare()), //se duce sa arunce din floare
                timedLaunch(),  //arunca bilele luate din a doua floare
                follow(follower,park())  //parcheaza
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        CommandScheduler.getInstance().reset();

        turret = new TurretSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        localisation = new LocalisationSubsystem(hardwareMap);
        lopata = new LopataSubsystem(hardwareMap);

        follower = localisation.getFollower();
        follower.setPose(start);
        follower.update();

        waitForStart();
        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {
            lopata.raise();

            CommandScheduler.getInstance().run();
            if (opModeIsActive())
                PoseStorage.pose = follower.pose();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path mergLansezPreload() {
        return Paths.line(start, mergLansezPreload).tangent();
    }

    public Path luamGarden() {
        return Paths.curve(luamGardenStart, luamGardenControl1, luamGarden).linear(luamGardenStart, luamGarden);
    }

    public Path mergLansezGarden() {
        return Paths.curve(luamGarden, mergLansezGardenControl1, mergLansezGardenControl2, mergLansezGarden).heading(Interpolator.piecewise().until(0.0001, Interpolator.linear(mergLansezGardenSegment1Start, mergLansezGardenSegment1End)).until(1, Interpolator.linear(mergLansezGardenSegment2Start, mergLansezGardenSegment2End)));
    }

    public Path iauFloareSiOLansezDupaDinAcelasiPunct() {
        return Paths.line(mergLansezGarden, iauFloareSiOLansezDupaDinAcelasiPunct).tangent();
    }

    public Path verificDacaAmDatTilt() {
        return Paths.curve(verificDacaAmDatTiltStart, verificDacaAmDatTiltControl1, verificDacaAmDatTilt).linear(verificDacaAmDatTiltStart, verificDacaAmDatTilt);
    }

    public Path luareDinFloare() {
        return Paths.curve(luareDinFloareStart, luareDinFloareControl1, luareDinFloareControl2, luareDinFloare).linear(luareDinFloareStart, luareDinFloare);
    }

    public Path aruncareDinFloare() {
        return Paths.line(aruncareDinFloareStart, aruncareDinFloare).linear(aruncareDinFloareStart, aruncareDinFloare);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, parkControl2, park).linear(parkStart, park);
    }
}