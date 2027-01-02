package org.firstinspires.ftc.teamcode.teleOps.teleOp;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;

import org.firstinspires.ftc.teamcode.commands.GetFlower;
import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.commands.Reloc;
import org.firstinspires.ftc.teamcode.commands.RelocAllience;
import org.firstinspires.ftc.teamcode.commands.Spit;
import org.firstinspires.ftc.teamcode.commands.Suck;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LopataSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

@TeleOp (name = "TeleOpOf")
@Configurable
public class TeleOpOf extends OpMode {
   private TelemetryManager telemetryM;

   private Follower follower;

   @Override
   public void init() {
      CommandScheduler.getInstance().reset();
      CommandScheduler.getInstance().setBulkReading(hardwareMap, LynxModule.BulkCachingMode.MANUAL);

      telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

      //subsisteme
      IntakeSubsystem intake = new IntakeSubsystem(hardwareMap);
      TurretSubsystem turret = new TurretSubsystem(hardwareMap);
      LocalisationSubsystem localisation = new LocalisationSubsystem(hardwareMap);
      LopataSubsystem lopata = new LopataSubsystem(hardwareMap);

      //setare pozitie dupa auto
      follower = localisation.getFollower();
      if (PoseStorage.pose != null)
         follower.setPose(PoseStorage.pose);
      else
         //coltul terenului +- dimenisunile robotului
         follower.setPose(new Pose(144 - 8.5, 0 + 8.5, Math.toRadians(90)));
      follower.update();

      GamepadEx gamepad = new GamepadEx(gamepad1);

      //init
      lopata.raise();
      turret.idle();

      //buttoane
      new GamepadButton(gamepad, GamepadKeys.Button.CROSS)
              .toggleWhenPressed( new Suck(intake) );
      new GamepadButton(gamepad, GamepadKeys.Button.CIRCLE)
              .toggleWhenPressed( new Spit(intake) );
      new GamepadButton(gamepad, GamepadKeys.Button.DPAD_DOWN)
              .toggleWhenPressed(new ParallelCommandGroup(
                      new GetFlower(lopata),
                      new Suck(intake)
              ));
      new GamepadButton(gamepad, GamepadKeys.Button.RIGHT_BUMPER)
              .whenPressed(new Spit(intake) :: cancel)
              .toggleWhenPressed( new Launch(turret, intake, localisation) );
      new GamepadButton(gamepad, GamepadKeys.Button.DPAD_UP)
              .whenPressed(new Reloc(follower));
      new GamepadButton(gamepad, GamepadKeys.Button.DPAD_LEFT)
              .whenPressed(new RelocAllience(follower));
   }

   @Override
   public void start() { PoseStorage.pose = null; }

   @Override
   public void loop() {
      CommandScheduler.getInstance().run();

      //miscare
      follower.manual(
              -gamepad1.left_stick_y,
              -gamepad1.left_stick_x,
              -gamepad1.right_stick_x
      );

      //telemetrie
      Pose pose = follower.pose();
      telemetryM.debug("x: ", pose.x());
      telemetryM.debug("y: ", pose.y());
      telemetryM.debug("heading: ", Math.toDegrees(pose.heading()));
      telemetryM.update(telemetry);
   }

   @Override
   public void stop() { CommandScheduler.getInstance().reset(); }
}