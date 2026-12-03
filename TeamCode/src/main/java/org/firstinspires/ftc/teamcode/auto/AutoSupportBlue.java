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
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.commands.Suck;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "AutoSupportBlue", group = "Autonomous")
public class AutoSupportBlue extends LinearOpMode {
   private Follower follower;
   private TurretSubsystem turret;
   private IntakeSubsystem intake;
   private LocalisationSubsystem localisation;
   
   private final PoseFactory poseFactory = PoseFactory.degrees();
   
   private final Pose start = poseFactory.of(78.9245, 10.3481, -90);
   private final Pose shootPreload = poseFactory.of(82.412, 23.9863, -90);
   private final Pose luamFloare = poseFactory.of(95.8255, 12.2653, -96.0404);
   private final Pose luamFloareControl1 = poseFactory.of(97.5153, 28.2346, 0);
   private final Pose shootFlower = poseFactory.of(95.6328, 23.4314, -89.0112);
   private final Pose park = poseFactory.of(129.995, 22.4428, 178.352);
   
   private static final long LAUNCH_TIME_MS = 3000;
   
   // Autonomous routine
   public Command autoRoutine() {
      return sequential(
         follow(follower, shootPreload()),
         timedLaunch(),
         deadline(
            follow(follower, luamFloare()),
            ivy(new Suck(intake))
         ),
         follow(follower, shootFlower()),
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
      
      follower = Constants.create(hardwareMap);
      follower.setPose(start);
      follower.update();
      
      turret = new TurretSubsystem(hardwareMap);
      intake = new IntakeSubsystem(hardwareMap);
      localisation = new LocalisationSubsystem(hardwareMap);
      
      waitForStart();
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
   
   public Path shootPreload() {
      return Paths.line(start, shootPreload).linear(start, shootPreload);
   }
   
   public Path luamFloare() {
      return Paths.curve(shootPreload, luamFloareControl1, luamFloare).tangent();
   }
   
   public Path shootFlower() {
      return Paths.line(luamFloare, shootFlower).reverseTangent();
   }
   
   public Path park() {
      return Paths.line(shootFlower, park).reverseTangent();
   }
}