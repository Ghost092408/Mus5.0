package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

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

@Autonomous (name = "AutoSoloRed", group = "Autonomous")
public class AutoSoloRed extends LinearOpMode {
   private Follower follower;
   private TurretSubsystem turret;
   private IntakeSubsystem intake;
   private LocalisationSubsystem localisation;
   
   private final PoseFactory poseFactory = PoseFactory.degrees();
   
   private final Pose start = poseFactory.of(55.0288, 11.4378, -90);
   private final Pose preload = poseFactory.of(55.0086, 20.5687, -90);
   private final Pose garden = poseFactory.of(12.0491, 8.519, -173.8289);
   private final Pose gardenControl1 = poseFactory.of(42.2943, 11.7892, 0);
   private final Pose goToSecondHive = poseFactory.of(38.7851, 21.6776, -69.6644);
   private final Pose goToSecondHiveControl1 = poseFactory.of(42.8337, 10.7535, 0);
   private final Pose shootGardenStart = poseFactory.of(38.7851, 21.6776, -90);
   private final Pose shootGarden = poseFactory.of(46.2059, 117.4785, 90);
   private final Pose shootGardenControl1 = poseFactory.of(6.8098, 96.3405, 0);
   private final Pose takeflower = poseFactory.of(46.3724, 127.2124, 89.0197);
   private final Pose shootFlower = poseFactory.of(46.7226, 116.7348, 91.9141);
   private final Pose park = poseFactory.of(15.4041, 117.0608, -0.5965);
   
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
   
   public Path preload() {
      return Paths.line(start, preload).linear(start, preload);
   }
   
   public Path garden() {
      return Paths.curve(preload, gardenControl1, garden).tangent();
   }
   
   public Path goToSecondHive() {
      return Paths.curve(garden, goToSecondHiveControl1, goToSecondHive).reverseTangent();
   }
   
   public Path shootGarden() {
      return Paths.curve(shootGardenStart, shootGardenControl1, shootGarden).linear(shootGardenStart, shootGarden);
   }
   
   public Path takeflower() {
      return Paths.line(shootGarden, takeflower).tangent();
   }
   
   public Path shootFlower() {
      return Paths.line(takeflower, shootFlower).reverseTangent();
   }
   
   public Path park() {
      return Paths.line(shootFlower, park).reverseTangent();
   }
}
