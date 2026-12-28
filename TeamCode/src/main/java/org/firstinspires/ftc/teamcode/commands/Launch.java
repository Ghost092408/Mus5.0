package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public class Launch extends CommandBase {
   private final Follower follower;
   private final IntakeSubsystem intake;
   private final TurretSubsystem turret;
   private final LocalisationSubsystem localisation;
   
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
      
      localisation.setHive();
   }
   
   @Override
   public void execute() {
      turret.setSpeed(localisation.getDistHive());
      turret.setAngle(turret.getSpeed());
      
      turret.turn(localisation.getAngle());
      
      if (turret.atSpeed()) {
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
