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
import org.firstinspires.ftc.teamcode.commands.LaunchNoTurn;
import org.firstinspires.ftc.teamcode.commands.Suck;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LopataSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.CameraSubsystem;

@Autonomous(name = "autodacucamera", group = "Autonomous")
public class autodacucamera extends LinearOpMode {
    private Follower follower;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private LocalisationSubsystem localisation;
    private LopataSubsystem lopata;
    private CameraSubsystem camera;

    private static final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(86.7434, 131.0706, -90);
    private final Pose path1 = poseFactory.of(87.111, 118.4471, -270);
    private final Pose path1Segment1Heading = poseFactory.of(87.111, 118.4471, -90);
    private final Pose path1Segment2Start = poseFactory.of(87.111, 118.4471, -90);
    private final Pose path1Segment2End = poseFactory.of(87.111, 118.4471, 90);
    private final Pose point2 = poseFactory.of(107.1628, 131, 0);
    private final Pose point2Segment1Start = poseFactory.of(107.1628, 131, 90);
    private final Pose point2Segment1End = poseFactory.of(107.1628, 131, 0);
    private final Pose point2Segment2Heading = poseFactory.of(107.1628, 131, 0);
    private final Pose point3Start = poseFactory.of(107.1628, 131, 0);
    private final Pose point3 = poseFactory.of(130.5296, 131, 0);
    private final Pose point4 = poseFactory.of(87.4576, 118.0833, 90);
    private final Pose point4Segment1Heading = poseFactory.of(87.4576, 118.0833, 0);
    private final Pose point4Segment2Start = poseFactory.of(87.4576, 118.0833, 0);
    private final Pose point4Segment2End = poseFactory.of(87.4576, 118.0833, 90);
    private final Pose point5Start = poseFactory.of(87.4576, 118.0833, 0);
    private final Pose point5 = poseFactory.of(126.4861, 39.056, 60);
    private final Pose point5Control1 = poseFactory.of(131.4503, 104.4089, 0);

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
                ivy(new LaunchNoTurn(turret, intake, localisation))
        );
    }

    public Command autoRoutine() {
        return sequential(
                deadline(
                        waitMs(1000),
                        ivy(new Suck(intake))
                ),
                follow(follower, path1()),
                timedLaunch(),
                follow(follower, path2()),
                deadline(
                        follow(follower, path3()),
                        ivy(new Suck(intake))
                ),
                deadline(
                        follow(follower, path4()),
                        ivy(new Suck(intake))
                ),
                timedLaunch(),
                follow(follower, path5())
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
        camera = new CameraSubsystem(hardwareMap);

        follower = localisation.getFollower();
        follower.setPose(start);
        follower.update();
        camera.pornesteAuto(start);

        waitForStart();
        if (isStopRequested()) return;

        schedule(autoRoutine());

        while (opModeIsActive()) {
            lopata.raise();

            CommandScheduler.getInstance().run();
            if (opModeIsActive())
                PoseStorage.pose = follower.pose();
            Scheduler.execute();
            camera.updateAuto(follower.pose());

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            camera.afiseaza(telemetry);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
        camera.close();
    }

    public Path path1() {
        return Paths.line(start, path1).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(path1Segment1Heading)).until(1, Interpolator.linear(path1Segment2Start, path1Segment2End)));
    }

    public Path path2() {
        return Paths.line(path1, point2).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(point2Segment1Start, point2Segment1End)).until(1, Interpolator.constant(point2Segment2Heading)));
    }

    public Path path3() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(point4Segment1Heading)).until(1, Interpolator.linear(point4Segment2Start, point4Segment2End)));
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }
}