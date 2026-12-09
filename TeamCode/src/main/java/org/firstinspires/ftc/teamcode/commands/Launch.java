package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.headingTolerance;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2y;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public class Launch extends CommandBase {
   private final Follower follower;
   private final IntakeSubsystem intake;
   private final TurretSubsystem turret;
   private final LocalisationSubsystem localisation;
   
   private TurnToCommand turnCommand;
   
   private TelemetryManager telemetryM;
   
   public Launch(Follower follower, TurretSubsystem turret, IntakeSubsystem intake, LocalisationSubsystem localisation) {
      this.follower = follower;
      this.intake = intake;
      this.turret = turret;
      this.localisation = localisation;
   }
   
   @Override
   public void initialize() {
      telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
      
      Pose pose = follower.pose();
      
      localisation.setHive();
      
      double x = (pose.x() < 72) ? hive1x : hive2x;
      double y = (pose.x() < 72) ? hive1y : hive2y;
      
      double targetAngle = localisation.getAngle(x, y);
      
      turnCommand = new TurnToCommand(follower, targetAngle, AngleUnit.DEGREES)
         .setHeadingTolerance(headingTolerance, AngleUnit.DEGREES);
      turnCommand.initialize();
   }
   
   @Override
   public void execute() {
      turret.setSpeed(localisation.getDistHive());
      turret.setAngle(turret.getSpeed());
      
      if (turnCommand != null) {
         turnCommand.execute();
      }
      
      if (turret.atSpeed() && turnCommand.isFinished()) {
         intake.setPowInt(1);
         intake.setPowTrans(1);
      }
      
      telemetryM.addData("dist", localisation.getDistHive());
      telemetryM.addData("target: ", turret.getSpeed());
      telemetryM.addData("viteza: ", turret.getVelocity());
      telemetryM.addData("rampPos: ", turret.getAngle());
   }
   
   @Override
   public void end(boolean interrupted) {
      turret.stop();
      intake.stop();
   }
}
