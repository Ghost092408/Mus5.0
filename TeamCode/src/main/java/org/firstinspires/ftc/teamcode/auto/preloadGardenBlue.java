package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.commands.Suck;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "preloadGardenBlue", group = "Autonomous")
public class preloadGardenBlue extends LinearOpMode {
   private Follower follower;
   private TurretSubsystem turret;
   private IntakeSubsystem intake;
   private LocalisationSubsystem localisation;

   private final PoseFactory poseFactory = PoseFactory.degrees();

   private final Pose start = poseFactory.of(86.649, 131.0875, 270);
   private final Pose launchStart = poseFactory.of(90.1906, 117.7339, 87);
   private final Pose launchStartSegment1Heading = poseFactory.of(90.1906, 117.7339, 270);
   private final Pose launchStartSegment2Start = poseFactory.of(90.1906, 117.7339, -90);
   private final Pose launchStartSegment2End = poseFactory.of(90.1906, 117.7339, 87);
   private final Pose turnGardenStart = poseFactory.of(90.1906, 117.7339, 0);
   private final Pose turnGarden = poseFactory.of(107.2533, 130.501, 0);
   private final Pose collectGardenStart = poseFactory.of(107.2533, 130.501, 0);
   private final Pose collectGarden = poseFactory.of(128.5486, 130.2756, 0);
   private final Pose launchGardenStart = poseFactory.of(128.5486, 130.2756, 0);
   private final Pose launchGarden = poseFactory.of(92.2451, 19.228, 283);
   private final Pose launchGardenControl1 = poseFactory.of(111.4329, 112.234, 0);
   private final Pose launchGardenControl2 = poseFactory.of(133.4129, 41.493, 0);
   private final Pose point5 = poseFactory.of(94.8066, 15.5074, 270);
   private final Pose point6Start = poseFactory.of(94.8066, 15.5074, 270);
   private final Pose point6 = poseFactory.of(92.8712, 19.0548, 300);
   private final Pose parkStart = poseFactory.of(92.8712, 19.0548, 270);
   private final Pose park = poseFactory.of(125.6665, 22.6768, 240);

   private static final long LAUNCH_TIME_MS = 3000;

   // Autonomous routine
   public Command autoRoutine() {
      return sequential(
              follow(follower, launchStart()),
              timedLaunch(),
              follow(follower, turnGarden()),
              deadline(
                      follow(follower, collectGarden()),
                      ivy(new Suck(intake))
              ),
              follow(follower, launchGarden()),
              timedLaunch(),
              follow(follower, path5()),
              follow(follower, path6()),
              timedLaunch(),
              follow(follower, park())
      );
   }

   public Command timedLaunch() {
      return deadline(
              waitMs(LAUNCH_TIME_MS),
              ivy(new Launch(turret, intake, localisation))
      );
   }

   // Wraps a SolverLib command so it can run inside Ivy groups
   private Command ivy(com.seattlesolvers.solverslib.command.Command command) {
      return Command.build()
              .setStart(command::initialize)
              .setExecute(command::execute)
              .setDone(command::isFinished)
              .setEnd(endCondition -> command.end(!command.isFinished()));
   }

   @Override
   public void runOpMode() {
      Scheduler.reset();
      CommandScheduler.getInstance().reset();

      localisation = new LocalisationSubsystem(hardwareMap);
      follower = localisation.getFollower();
      follower.setPose(start);
      follower.update();

      turret = new TurretSubsystem(hardwareMap);
      intake = new IntakeSubsystem(hardwareMap);

      waitForStart();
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

   public Path launchStart() {
      return Paths.line(start, launchStart).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(launchStartSegment1Heading)).until(1, Interpolator.linear(launchStartSegment2Start, launchStartSegment2End)));
   }

   public Path turnGarden() {
      return Paths.line(turnGardenStart, turnGarden).linear(turnGardenStart, turnGarden);
   }

   public Path collectGarden() {
      return Paths.line(collectGardenStart, collectGarden).linear(collectGardenStart, collectGarden);
   }

   public Path launchGarden() {
      return Paths.curve(launchGardenStart, launchGardenControl1, launchGardenControl2, launchGarden).linear(launchGardenStart, launchGarden);
   }

   public Path path5() {
      return Paths.line(launchGarden, point5).constant(point5);
   }

   public Path path6() {
      return Paths.line(point6Start, point6).linear(point6Start, point6);
   }

   public Path park() {
      return Paths.line(parkStart, park).linear(parkStart, park);
   }
}
