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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.commands.Suck;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "fullsolocupreloadaliantared", group = "Autonomous")
public class fullsolocupreloadaliantared extends LinearOpMode {
    private Follower follower;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private LocalisationSubsystem localisation;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose startPos = poseFactory.of(54.3288, 10.3216, 90);
    private final Pose shoot1 = poseFactory.of(54.6412, 19.6265, 270);
    private final Pose point2 = poseFactory.of(45.7084, 9.9075, 180);
    private final Pose intake1 = poseFactory.of(13.8322, 9.6474, 180);
    private final Pose shoot2Start = poseFactory.of(13.8322, 9.6474, 180);
    private final Pose shoot2 = poseFactory.of(35.2585, 118.3285, 120);
    private final Pose shoot2Control1 = poseFactory.of(26.0149, 91.7173, 0);
    private final Pose intake2 = poseFactory.of(35.0544, 129.4625, 90);
    private final Pose shoot3Start = poseFactory.of(35.0544, 129.4625, 90);
    private final Pose shoot3 = poseFactory.of(35.4988, 112.1733, 120);
    private final Pose point7 = poseFactory.of(46.6848, 126.2293, 90);
    private final Pose shoot4Start = poseFactory.of(46.6848, 126.2293, 90);
    private final Pose shoot4 = poseFactory.of(30.4797, 23.391, 240);
    private final Pose shoot4Control1 = poseFactory.of(9.4904, 112.9594, 0);
    private final Pose point9Start = poseFactory.of(30.4797, 23.391, 240);
    private final Pose point9 = poseFactory.of(16.673, 47.3313, 180);
    private final Pose shoot5Start = poseFactory.of(16.673, 47.3313, 180);
    private final Pose shoot5 = poseFactory.of(37.8396, 22.8028, 240);
    private final Pose camera = poseFactory.of(13.9836, 91.7017, 240);

    private static final long LAUNCH_TIME_MS = 3000;

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, shoot1()),
                timedLaunch(),

                intoarceLa(180),
                follow(follower, path2()),
                deadline(
                        follow(follower, intake1()),
                        ivy(new Suck(intake))
                ),

                follow(follower, shoot2()),
                timedLaunch(),

                intoarceLa(90),
                deadline(
                        follow(follower, intake2()),
                        ivy(new Suck(intake))
                ),

                follow(follower, shoot3()),
                timedLaunch(),

                intoarceLa(90),
                follow(follower, path7()),
                follow(follower, shoot4()),
                timedLaunch(),

                follow(follower, path9()),
                follow(follower, shoot5()),
                timedLaunch(),

                follow(follower, camera())
        );
    }

    public Command timedLaunch() {
        return deadline(
                waitMs(LAUNCH_TIME_MS),
                ivy(new Launch(turret, intake, localisation))
        );
    }

    // Adaptorul din exemplu: Ivy apeleaza direct metodele comenzii SolversLib.
    private Command ivy(com.seattlesolvers.solverslib.command.Command command) {
        return Command.build()
                .setStart(command::initialize)
                .setExecute(command::execute)
                .setDone(command::isFinished)
                .setEnd(endCondition -> command.end(!command.isFinished()));
    }

    // Rotire pe loc catre un unghi absolut, in grade.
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

        localisation = new LocalisationSubsystem(hardwareMap);
        follower = localisation.getFollower();
        follower.setPose(startPos);
        follower.update();

        turret = new TurretSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);

        waitForStart();
        if (isStopRequested()) return;
        schedule(autoRoutine());

        while (opModeIsActive()) {
            CommandScheduler.getInstance().run();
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

    public Path shoot1() {
        return Paths.line(startPos, shoot1).linear(startPos, shoot1);
    }

    public Path path2() {
        return Paths.line(shoot1, point2).constant(point2);
    }

    public Path intake1() {
        return Paths.line(point2, intake1).constant(intake1);
    }

    public Path shoot2() {
        return Paths.curve(shoot2Start, shoot2Control1, shoot2)
                .linear(shoot2Start, shoot2);
    }

    public Path intake2() {
        return Paths.line(shoot2, intake2).constant(intake2);
    }

    public Path shoot3() {
        return Paths.line(shoot3Start, shoot3).linear(shoot3Start, shoot3);
    }

    public Path path7() {
        return Paths.line(shoot3, point7).constant(point7);
    }

    public Path shoot4() {
        return Paths.curve(shoot4Start, shoot4Control1, shoot4)
                .linear(shoot4Start, shoot4);
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path shoot5() {
        return Paths.line(shoot5Start, shoot5).linear(shoot5Start, shoot5);
    }

    // Traseul catre punctul camera; integrarea camerei se adauga ulterior.
    public Path camera() {
        return Paths.line(shoot5, camera).constant(camera);
    }
}
