package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.commands.Suck;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "fullsolofarapreloadaliantared", group = "Autonomous")
public class fullsolofarapreloadaliantared extends LinearOpMode {
    private Follower follower;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private LocalisationSubsystem localisation;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPos = poseFactory.of(54.3288, 11.1046, 90);
    private final Pose point1 = poseFactory.of(54.6412, 19.6265, 270);
    private final Pose point2 = poseFactory.of(45.8203, 8.6771, 180);
    private final Pose redSolo = poseFactory.of(13.4966, 7.7458, 180);
    private final Pose point4Start = poseFactory.of(13.4966, 7.7458, 180);
    private final Pose point4 = poseFactory.of(26.4218, 101.1025, 90);
    private final Pose point4Control1 = poseFactory.of(36.9769, 89.0327, 0);
    private final Pose point5Start = poseFactory.of(26.4218, 101.1025, 0);
    private final Pose point5 = poseFactory.of(36.1594, 116.0615, 120);
    private final Pose point6 = poseFactory.of(46.6848, 126.2293, 90);
    private final Pose point7 = poseFactory.of(57.7184, 115.0765, 90);
    private final Pose point7Segment1Start = poseFactory.of(57.7184, 115.0765, 90);
    private final Pose point7Segment1End = poseFactory.of(57.7184, 115.0765, 90);
    private final Pose point8Start = poseFactory.of(57.7184, 115.0765, 180);
    private final Pose point8 = poseFactory.of(16.6094, 46.4337, 180);
    private final Pose point8Control1 = poseFactory.of(9.2667, 113.9661, 0);
    private final Pose point9Start = poseFactory.of(16.6094, 46.4337, 180);
    private final Pose point9 = poseFactory.of(35.7827, 23.8923, 240);
    private final Pose camera = poseFactory.of(13.0888, 101.8808, 0);

    private static final long LAUNCH_TIME_MS = 3000;

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                timedLaunch(),

                intoarceLa(180),
                follow(follower, path2()),

                // Intake-ul ruleaza in paralel cu redSolo si se opreste la final.
                deadline(
                        follow(follower, redSolo()),
                        ivy(new Suck(intake))
                ),

                follow(follower, path4()),
                intoarceLa(0),
                follow(follower, path5()),
                timedLaunch(),

                intoarceLa(90),
                follow(follower, path6()),
                follow(follower, path7()),
                timedLaunch(),

                intoarceLa(180),
                follow(follower, path8()),
                follow(follower, path9()),
                timedLaunch(),

                intoarceLa(0),
                follow(follower, camera())
        );
    }

    public Command timedLaunch() {
        return deadline(
                waitMs(LAUNCH_TIME_MS),
                ivy(new Launch(turret, intake, localisation))
        );
    }


    private Command ivy(com.seattlesolvers.solverslib.command.Command command) {
        return Command.build()
                .setStart(command::initialize)
                .setExecute(command::execute)
                .setDone(command::isFinished)
                .setEnd(endCondition -> command.end(!command.isFinished()));
    }


    private Command intoarceLa(double grade) {
        return Command.build()
                .setStart(() -> {
                    Pose acum = follower.pose();
                    Pose tinta = poseFactory.of(acum.x(), acum.y(), grade);
                    follower.hold(tinta);
                })
                .setDone(() -> {
                    double diferenta = Math.toRadians(grade) - follower.pose().heading();
                    double eroare = Math.atan2(Math.sin(diferenta), Math.cos(diferenta));
                    return Math.abs(eroare) <= Math.toRadians(2);
                });
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        CommandScheduler.getInstance().reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPos);
        follower.update();

        turret = new TurretSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        localisation = new LocalisationSubsystem(hardwareMap);

        waitForStart();
        if (isStopRequested()) return;
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            CommandScheduler.getInstance().run();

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

    public Path path1() {
        return Paths.line(startPos, point1).linear(startPos, point1);
    }

    public Path path2() {
        return Paths.line(point1, point2).constant(point2);
    }

    public Path redSolo() {
        return Paths.line(point2, redSolo).constant(redSolo);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4)
                .linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).heading(
                Interpolator.piecewise().until(1,
                        Interpolator.linear(point7Segment1Start, point7Segment1End))
        );
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8)
                .linear(point8Start, point8);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }


    public Path camera() {
        return Paths.line(point9, camera).constant(camera);
    }
}
