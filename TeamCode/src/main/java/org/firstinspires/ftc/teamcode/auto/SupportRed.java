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

@Autonomous(name = "SupportRed", group = "Autonomous")
public class SupportRed extends LinearOpMode {
   private Follower follower;
   private TurretSubsystem turret;
   private IntakeSubsystem intake;
   private LocalisationSubsystem localisation;
   private LopataSubsystem lopata;

   private static final PoseFactory poseFactory = PoseFactory.degrees();

   private final Pose start = poseFactory.of(62.8551, 131.4062, 90);
   private final Pose startCuAruncareaPreload = poseFactory.of(62.7465, 119.2662, -270);
   private final Pose startCuAruncareaPreloadSegment1Start = poseFactory.of(62.7465, 119.2662, -90);
   private final Pose startCuAruncareaPreloadSegment1End = poseFactory.of(62.7465, 119.2662, -90);
   private final Pose startCuAruncareaPreloadSegment2Start = poseFactory.of(62.7465, 119.2662, -90);
   private final Pose startCuAruncareaPreloadSegment2End = poseFactory.of(62.7465, 119.2662, 90);
   private final Pose parkStart = poseFactory.of(62.7465, 119.2662, 90);
   private final Pose park = poseFactory.of(14.2496, 118.8627, 0);
   private final Pose parkControl1 = poseFactory.of(40.687, 110.749, 0);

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
              waitMs(8000), //asteapta 8sec pana da alianta tip la hive
              deadline(
                      waitMs(1000),
                      ivy(new Suck(intake))
              ),
              follow(follower, startCuAruncareaPreload()),
              timedLaunch(),            //arunca bilele in hive
              follow(follower, park()) // parcheaza
      );}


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

      // MODIFIED (turret hold): lock the turret in its initial (center) position.
      // Why it moved before: a servo gets no signal until its first set() call, so it is
      // "limp" and the turret swings freely from momentum when the robot turns. Before this
      // change, the first set() only happened inside Launch, AFTER the turning path.
      // How this fixes it: turn(0) sends servo position 0.5 + 0/240 = 0.5 to both turret
      // servos (the same center position that turret.idle() uses). Once a position is sent,
      // the servo keeps actively holding it, so one call here is enough - the turret stays
      // locked during the 8s wait, the intake and the whole turning path.
      // What stays the same: Launch still aims the turret at the hive while shooting, and
      // when Launch ends it calls turret.idle(), which puts the turret back at 0.5, so it is
      // also held during parking. turn(0) does not touch the flywheels or the ramp (limba).
      turret.turn(0);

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
      return Paths.line(start, startCuAruncareaPreload).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(startCuAruncareaPreloadSegment1Start, startCuAruncareaPreloadSegment1End)).until(1, Interpolator.linear(startCuAruncareaPreloadSegment2Start, startCuAruncareaPreloadSegment2End)));
   }

   public Path park() {
      return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
   }
}