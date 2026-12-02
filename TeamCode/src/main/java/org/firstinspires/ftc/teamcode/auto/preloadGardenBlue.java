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
   
   private final Pose start = poseFactory.of(86.649, 131.0875, 90);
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
   
   // Cât timp așteptăm camera să vadă ceva înainte să decidem (ms)
   private static final long CAMERA_WAIT_MS = 500;
   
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
         chooseAfterGarden()   // aici se verifică camera, la runtime
      );
   }
   
   public Command timedLaunch() {
      return deadline(
         waitMs(LAUNCH_TIME_MS),
         ivy(new Launch(turret, intake, localisation))
      );
   }
   
   // Citește camera exact în momentul în care ajunge aici
   // și programează ramura potrivită. Se termină imediat,
   // ramura aleasă rulează apoi singură în Scheduler.
   private Command chooseAfterGarden() {
      return Command.build()
         .setStart(() -> {
            if (isTilted()) {
               schedule(tiltedCase());
            } else {
               schedule(normalCase());
            }
         })
         .setDone(() -> true);
   }
   
   // Cazul 1: ai dat tilt -> restul programului (park)
   private Command tiltedCase() {
      return sequential(
         follow(follower, park())
      );
   }
   
   // Cazul 2: NU ai dat tilt -> te întorci de unde ai dat preload,
   // arunci garden-ul de acolo, apoi restul programului (park)
   private Command normalCase() {
      return sequential(
         follow(follower, returnToPreload()),
         timedLaunch(),
         follow(follower, parkFromPreload())
      );
   }
   
   // ======= AICI pui citirea reală din cameră =======
   // Ar trebui să returneze true dacă camera confirmă tilt-ul.
   // Exemplu, dacă adaugi în LocalisationSubsystem o metodă:
   //    public boolean isTilted() { ... }
   // atunci aici faci:
   //    return localisation.isTilted();
   private boolean isTilted() {
      return false; // placeholder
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
         telemetry.addData("tilted", isTilted());
         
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
   
   // De la launch garden înapoi la poziția de unde ai dat preload
   public Path returnToPreload() {
      return Paths.line(launchGarden, launchStart).linear(launchGarden, launchStart);
   }
   
   // De la poziția de preload la park
   public Path parkFromPreload() {
      return Paths.line(launchStart, park).linear(launchStart, park);
   }
   
   public Path park() {
      return Paths.line(parkStart, park).linear(parkStart, park);
   }
}