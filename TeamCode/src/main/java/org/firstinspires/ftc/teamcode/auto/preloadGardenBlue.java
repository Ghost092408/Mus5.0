package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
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
import org.firstinspires.ftc.teamcode.subsystems.CameraSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@Autonomous(name = "preloadGardenBlue", group = "Autonomous")
@Configurable
public class preloadGardenBlue extends LinearOpMode {
   // COMPLETEAZA cu ID-urile reale. -1 nu reprezinta un tag de pe teren.
   // Aceasta varianta presupune ca cele doua situatii au ID-uri distincte.
   public static int ID_HIVE_CAZUT = -1;
   public static int ID_HIVE_RIDICAT = -1;

   // 270 a fost orientarea fizica confirmata anterior.
   // Daca ai schimbat amplasarea initiala la 90, modifica aceasta valoare.
   public static double START_HEADING_DEGREES = 270;

   private static final long LAUNCH_TIME_MS = 3000;

   private Follower follower;
   private TurretSubsystem turret;
   private IntakeSubsystem intake;
   private LocalisationSubsystem localisation;
   private CameraSubsystem vedere;

   private boolean hiveCazut = false;
   private boolean hiveConfirmat = false;
   private boolean verificareActiva = false;

   private final PoseFactory poseFactory = PoseFactory.degrees();
   private Pose start;

   // Punctele comune celor doua variante.
   private final Pose launchStart = poseFactory.of(90.1906, 117.7339, 87);
   private final Pose launchStartSegment1Heading = poseFactory.of(90.1906, 117.7339, 270);
   private final Pose launchStartSegment2Start = poseFactory.of(90.1906, 117.7339, -90);
   private final Pose launchStartSegment2End = poseFactory.of(90.1906, 117.7339, 87);
   private final Pose turnGardenStart = poseFactory.of(90.1906, 117.7339, 0);
   private final Pose turnGarden = poseFactory.of(107.2533, 130.501, 0);
   private final Pose collectGardenStart = poseFactory.of(107.2533, 130.501, 0);
   private final Pose collectGarden = poseFactory.of(128.5486, 130.2756, 0);

   // Varianta originala: hive-ul a cazut dupa prima tragere.
   private final Pose launchGardenStart = poseFactory.of(128.5486, 130.2756, 0);
   private final Pose launchGarden = poseFactory.of(92.2451, 19.228, 283);
   private final Pose launchGardenControl1 = poseFactory.of(111.4329, 112.234, 0);
   private final Pose launchGardenControl2 = poseFactory.of(133.4129, 41.493, 0);
   private final Pose point5 = poseFactory.of(94.8066, 15.5074, 270);
   private final Pose point6Start = poseFactory.of(94.8066, 15.5074, 270);
   private final Pose point6 = poseFactory.of(92.8712, 19.0548, 300);
   private final Pose launchGarden_2Start = poseFactory.of(92.8712, 19.0548, 270);
   private final Pose launchGarden_2 = poseFactory.of(119.82, 22.6768, 240);

   // Varianta suplimentara: hive-ul este confirmat ca ramas in picioare.
   private final Pose point4Start = poseFactory.of(128.5486, 130.2756, 0);
   private final Pose point4 = poseFactory.of(94.6343, 112.0077, 70);
   private final Pose launchGardenStartFaraTilt = poseFactory.of(94.6343, 112.0077, 0);
   private final Pose launchGardenControl1FaraTilt = poseFactory.of(119.8222, 118.1624, 0);
   private final Pose point6FaraTilt = poseFactory.of(94.8066, 15.5074, 270);
   private final Pose point7Start = poseFactory.of(94.8066, 15.5074, 270);
   private final Pose point7 = poseFactory.of(92.8712, 19.0548, 300);
   private final Pose parkStart = poseFactory.of(92.8712, 19.0548, 270);
   private final Pose park = poseFactory.of(125.6665, 22.6768, 240);

   public Command autoRoutine() {
      return sequential(
              follow(follower, launchStart()),
              timedLaunch(),

              // Citim camera DUPA prima tragere, nu la construirea rutinei.
              verificaHive(),

              follow(follower, turnGarden()),
              deadline(
                      follow(follower, collectGarden()),
                      ivy(new Suck(intake))
              ),

              conditional(
                      () -> hiveCazut,
                      autoCuTilt(),
                      autoFaraTilt()
              )
      );
   }

   public Command autoCuTilt() {
      return sequential(
              follow(follower, launchGarden()),
              timedLaunch(),
              follow(follower, path5()),
              follow(follower, path6()),
              timedLaunch(),
              follow(follower, launchGarden_2())
      );
   }

   public Command autoFaraTilt() {
      return sequential(
              follow(follower, path4()),
              timedLaunch(),
              follow(follower, launchGardenFaraTilt()),
              timedLaunch(),
              follow(follower, path6FaraTilt()),
              follow(follower, path7()),
              timedLaunch(),
              follow(follower, park())
      );
   }

   private boolean iduriConfigurate() {
      return ID_HIVE_CAZUT >= 0
              && ID_HIVE_RIDICAT >= 0
              && ID_HIVE_CAZUT != ID_HIVE_RIDICAT;
   }

   public Command verificaHive() {
      return Command.build()
              .setStart(() -> {
                 hiveConfirmat = false;
                 verificareActiva = true;
              })
              .setExecute(() -> {
                 if (hiveConfirmat || !iduriConfigurate()) return;

                 boolean vedeCazut = vedere.VedeAprilTag(ID_HIVE_CAZUT);
                 boolean vedeRidicat = vedere.VedeAprilTag(ID_HIVE_RIDICAT);

                 // Niciun tag sau ambele taguri: nu alegem o strategie.
                 if (vedeCazut == vedeRidicat) return;

                 hiveCazut = vedeCazut;
                 hiveConfirmat = true;
              })
              .setDone(() -> hiveConfirmat)
              .setEnd(endCondition -> verificareActiva = false);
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

   // Metoda pastrata pentru o rotire pe loc, daca vrei sa o adaugi in strategie.
   // Gradele sunt orientari absolute pe teren.
   public Command intoarceLa(double grade) {
      final Pose[] tinta = new Pose[1];
      return Command.build()
              .setStart(() -> {
                 Pose acum = follower.pose();
                 tinta[0] = poseFactory.of(acum.x(), acum.y(), grade);
                 follower.hold(tinta[0]);
              })
              .setDone(() -> {
                 if (tinta[0] == null) return false;
                 double diferenta = tinta[0].heading() - follower.pose().heading();
                 double eroare = Math.atan2(Math.sin(diferenta), Math.cos(diferenta));
                 return Math.abs(eroare) <= Math.toRadians(2);
              });
   }

   @Override
   public void runOpMode() {
      Scheduler.reset();
      CommandScheduler.getInstance().reset();

      // Folosim un singur Follower, actualizat de periodic() din localisation.
      localisation = new LocalisationSubsystem(hardwareMap);
      follower = localisation.getFollower();
      start = poseFactory.of(86.649, 131.0875, START_HEADING_DEGREES);
      follower.setPose(start);
      follower.update();

      turret = new TurretSubsystem(hardwareMap);
      intake = new IntakeSubsystem(hardwareMap);
      vedere = new CameraSubsystem(hardwareMap);
      vedere.alegcebilevreau(2);
      vedere.start();

      telemetry.addData("Heading initial (grade)", START_HEADING_DEGREES);
      telemetry.addData("ID hive cazut", ID_HIVE_CAZUT);
      telemetry.addData("ID hive ridicat", ID_HIVE_RIDICAT);
      if (!iduriConfigurate()) {
         telemetry.addLine("Completeaza ID-urile reale, distincte, inainte de START.");
      }
      telemetry.update();

      waitForStart();
      if (isStopRequested()) return;
      if (!iduriConfigurate()) {
         telemetry.addLine("Auto nu a pornit: ID-urile celor doua cazuri nu sunt configurate.");
         telemetry.update();
         return;
      }

      schedule(autoRoutine());

      while (opModeIsActive()) {
         vedere.update();
         CommandScheduler.getInstance().run();
         Scheduler.execute();

         telemetry.addData("x", follower.pose().x());
         telemetry.addData("y", follower.pose().y());
         telemetry.addData("heading (grade)", Math.toDegrees(follower.pose().heading()));
         telemetry.addData("Verific camera", verificareActiva);
         telemetry.addData("Stare hive", !hiveConfirmat ? "Necunoscuta"
                 : (hiveCazut ? "Cazut: traseul original" : "Ridicat: path4 si tragere in plus"));

         if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
         }
         telemetry.update();
         idle();
      }
   }

   public Path launchStart() {
      return Paths.line(start, launchStart).heading(
              Interpolator.piecewise()
                      .until(0.5, Interpolator.constant(launchStartSegment1Heading))
                      .until(1, Interpolator.linear(launchStartSegment2Start, launchStartSegment2End))
      );
   }

   public Path turnGarden() {
      return Paths.line(turnGardenStart, turnGarden).linear(turnGardenStart, turnGarden);
   }

   public Path collectGarden() {
      return Paths.line(collectGardenStart, collectGarden).linear(collectGardenStart, collectGarden);
   }

   public Path launchGarden() {
      return Paths.curve(launchGardenStart, launchGardenControl1, launchGardenControl2, launchGarden)
              .linear(launchGardenStart, launchGarden);
   }

   public Path path5() {
      return Paths.line(launchGarden, point5).constant(point5);
   }

   public Path path6() {
      return Paths.line(point6Start, point6).linear(point6Start, point6);
   }

   public Path launchGarden_2() {
      return Paths.line(launchGarden_2Start, launchGarden_2)
              .linear(launchGarden_2Start, launchGarden_2);
   }

   public Path path4() {
      return Paths.line(point4Start, point4).linear(point4Start, point4);
   }

   public Path launchGardenFaraTilt() {
      return Paths.curve(launchGardenStartFaraTilt, launchGardenControl1FaraTilt,
                      launchGardenControl2, launchGarden)
              .linear(launchGardenStartFaraTilt, launchGarden);
   }

   public Path path6FaraTilt() {
      return Paths.line(launchGarden, point6FaraTilt).constant(point6FaraTilt);
   }

   public Path path7() {
      return Paths.line(point7Start, point7).linear(point7Start, point7);
   }

   public Path park() {
      return Paths.line(parkStart, park).linear(parkStart, park);
   }
}
