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

@Autonomous(name = "SupportWithFlower", group = "Autonomous")
public class SupportwithFlower extends LinearOpMode {
    private Follower follower;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private LocalisationSubsystem localisation;
    private LopataSubsystem lopata;

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(62.9517, 131.2733, -90);
    private final Pose startCuAruncareaPreload = poseFactory.of(62.0074, 118.7017, -90);
    private final Pose luareDinFloareStart = poseFactory.of(62.0074, 118.7017, -90);
    private final Pose luareDinFloare = poseFactory.of(46.5496, 129.3764, 90);
    private final Pose luareDinFloareControl1 = poseFactory.of(48.3729, 114.7537, 0);
    private final Pose aruncareDeLaFloareStart = poseFactory.of(46.5496, 129.3764, 90);
    private final Pose aruncareDeLaFloare = poseFactory.of(58.0008, 117.8304, 90);
    private final Pose aruncareDeLaFloareControl1 = poseFactory.of(54.6394, 118.9299, 0);
    private final Pose park = poseFactory.of(15.5049, 116.5143, 1.7738);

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
                waitMs(8000),  //asteapta 8sec pana da alianta tip la hive
                deadline(
                        waitMs(1000),
                        ivy(new Suck(intake))
                ),
                follow(follower, startCuAruncareaPreload()),
                timedLaunch(),       //arunca bilele in hive
                follow(follower, luareDinFloare()),    //se duce sa ia din floare
                deadline(
                        waitMs(1600),
                        ivy(new Suck(intake))  //ia din floare timp de 1,6sec
                ),
                follow(follower,aruncareDeLaFloare()),
                timedLaunch(),     //arunca bilele in hive (cele luate din floare)
                follow(follower, park()) //parcheaza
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

    public Path startCuAruncareaPreload() {
        return Paths.line(start, startCuAruncareaPreload).linear(start, startCuAruncareaPreload);
    }

    public Path luareDinFloare() {
        return Paths.curve(luareDinFloareStart, luareDinFloareControl1, luareDinFloare).linear(luareDinFloareStart, luareDinFloare);
    }

    public Path aruncareDeLaFloare() {
        return Paths.curve(aruncareDeLaFloareStart, aruncareDeLaFloareControl1, aruncareDeLaFloare).linear(aruncareDeLaFloareStart, aruncareDeLaFloare);
    }

    public Path park() {
        return Paths.line(aruncareDeLaFloare, park).reverseTangent();
    }
}
