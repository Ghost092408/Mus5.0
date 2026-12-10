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
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.commands.LaunchNoTurn;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LopataSubsystem;

@Autonomous(name = "shootSuport", group = "Autonomous")
public class shootSuport extends LinearOpMode {
   private Follower follower;
   private TurretSubsystem turret;
   private IntakeSubsystem intake;
   private LocalisationSubsystem localisation;
   private LopataSubsystem lopata;
   
   private static final PoseFactory poseFactory = PoseFactory.degrees();
   
   private final Pose start = poseFactory.of(78.5953, 10.1253, 90);
   private final Pose path1 = poseFactory.of(84.0763, 20.3399, 270);
   private final Pose path1Segment1Heading = poseFactory.of(84.0763, 20.3399, 90);
   private final Pose path1Segment2Start = poseFactory.of(84.0763, 20.3399, 90);
   private final Pose path1Segment2End = poseFactory.of(84.0763, 20.3399, -90);
   private final Pose point2Start = poseFactory.of(84.0763, 20.3399, 270);
   private final Pose point2 = poseFactory.of(131.093, 22.8589, 90);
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
   
   // Autonomous routine
   public Command autoRoutine() {
      return sequential(
         deadline(
            waitMs(6000)
         ),
         follow(follower, path1()),
         timedLaunch(),
         follow(follower, path2())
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
         telemetry.addData("dist", localisation.getDistHive());
         
         if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
         }
         
         telemetry.update();
      }
   }
   
   public Path path1() {
      return Paths.line(start, path1).heading(Interpolator.piecewise().until(0.5, Interpolator.constant(path1Segment1Heading)).until(1, Interpolator.linear(path1Segment2Start, path1Segment2End)));
   }
   
   public Path path2() {
      return Paths.line(point2Start, point2).linear(point2Start, point2);
   }
}