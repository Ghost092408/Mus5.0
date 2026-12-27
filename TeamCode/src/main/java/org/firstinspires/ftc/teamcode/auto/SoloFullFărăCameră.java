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

    private final Pose start = poseFactory.of(54.6363, 10.0936, 90);
    private final Pose mergLansezPreload = poseFactory.of(54.5194, 19.9253, 90.6809);
    private final Pose luamGardenStart = poseFactory.of(54.5194, 19.9253, 180);
    private final Pose luamGarden = poseFactory.of(11.8287, 7.9771, 180);
    private final Pose luamGardenControl1 = poseFactory.of(43.024, 8.8108, 0);
    private final Pose mergLansezGarden = poseFactory.of(43.9958, 119.9737, 90);
    private final Pose mergLansezGardenControl1 = poseFactory.of(13.7269, 34.4028, 0);
    private final Pose mergLansezGardenControl2 = poseFactory.of(31.0665, 114.2899, 0);
    private final Pose mergLansezGardenSegment1Start = poseFactory.of(43.9958, 119.9737, -180);
    private final Pose mergLansezGardenSegment1End = poseFactory.of(43.9958, 119.9737, -180);
    private final Pose mergLansezGardenSegment2Start = poseFactory.of(43.9958, 119.9737, 180);
    private final Pose mergLansezGardenSegment2End = poseFactory.of(43.9958, 119.9737, 90);
    private final Pose iauFloareSiOLansezDupaDinAcelasiPunct = poseFactory.of(44.3386, 123.841, 84.9345);
    private final Pose verificDacaAmDatTiltStart = poseFactory.of(44.3386, 123.841, 0);
    private final Pose verificDacaAmDatTilt = poseFactory.of(55.9998, 109.6751, 0);
    private final Pose verificDacaAmDatTiltControl1 = poseFactory.of(57.7044, 114.9282, 0);
    private final Pose luareDinFloareStart = poseFactory.of(55.9998, 109.6751, 0);
    private final Pose luareDinFloare = poseFactory.of(16.8313, 44.9462, 0);
    private final Pose luareDinFloareControl1 = poseFactory.of(12.6451, 118.8133, 0);
    private final Pose luareDinFloareControl2 = poseFactory.of(42.7949, 40.9926, 0);
    private final Pose aruncareDinFloareStart = poseFactory.of(16.8313, 44.9462, 0);
    private final Pose aruncareDinFloare = poseFactory.of(54.9399, 19.6241, 0);
    private final Pose parkStart = poseFactory.of(54.9399, 19.6241, 0);
    private final Pose park = poseFactory.of(11.9449, 92.877, 0);
    private final Pose parkControl1 = poseFactory.of(20.8399, 36.4671, 0);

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
                timedLaunch(), //aruncare preload -- 1 tilt
                deadline(
                follow(follower, luamGarden()),  //ia din garden
                ivy(new Suck(intake))
                ),
                follow(follower, mergLansezGarden()),// merge sa ia lanseze garden
                timedLaunch(),  //lanseaza bilele din garden -- 1,5 tilt
                follow(follower, iauFloareSiOLansezDupaDinAcelasiPunct()),    //se duce sa ia din floare
                deadline(
                        waitMs(1600),
                        ivy(new Suck(intake))  //ia din floare timp de 1,6sec
                ),
                timedLaunch(),  //arunca bilele din floare din aceeași poziție de unde am luat din floare -- 2 tilt
                follow(follower, verificDacaAmDatTilt()),
                follow(follower, luareDinFloare()), //se duce sa ia din cealalta floare
                deadline(
                        waitMs(1600),
                        ivy(new Suck(intake)) //ia din a doua floare timp de 1,6 sec
                ),
                follow(follower, aruncareDinFloare()), //se duce la pozitie sa arunce bilele din floare
                timedLaunch(),  //arunca bilele luate din a doua floare -- 2,5 tilt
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
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }
}