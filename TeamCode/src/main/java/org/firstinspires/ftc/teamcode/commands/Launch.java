package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public class Launch extends CommandBase {
   private final IntakeSubsystem intake;
   private final TurretSubsystem turret;
   private final LocalisationSubsystem localisation;
   
   private TelemetryManager telemetryM;
   
   public Launch(TurretSubsystem turret, IntakeSubsystem intake, LocalisationSubsystem localisation) {
      this.intake = intake;
      this.turret = turret;
      this.localisation = localisation;
   }
   
   @Override
   public void initialize() {
      telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
   }
   
   @Override
   public void execute() {
      turret.setSpeed(localisation.getDistHive());
      turret.setAngle(turret.getSpeed());
      
      turret.turn(localisation.getAngle());
      
      if (turret.atSpeed() && Math.abs(localisation.getAngle()) <= 120) {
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
      turret.idle();
      intake.stop();
   }
}
