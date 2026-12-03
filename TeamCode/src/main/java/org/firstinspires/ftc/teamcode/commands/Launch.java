package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public class Launch extends CommandBase {
   private final IntakeSubsystem intake;
   private final TurretSubsystem turret;
   private final LocalisationSubsystem localisation;

   private TelemetryManager telemetryM;

   public Launch(TurretSubsystem turret, IntakeSubsystem intake,
                 LocalisationSubsystem localisation) {
      this.intake = intake;
      this.turret = turret;
      this.localisation = localisation;
   }

   @Override
   public void initialize() {
      telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
      // Alege hive1 sau hive2 din pozitia curenta, ca in Test4.
      localisation.setHive();
      // Urmatoarea tragere incepe cu starea PID resetata.
      turret.stop();
   }

   @Override
   public void execute() {
      double dist = localisation.getDistHive();
      turret.setSpeed(dist);
      turret.setAngle(turret.getSpeed());

      if (turret.atSpeed()) {
         intake.setPowInt(1);
         intake.setPowTrans(1);
      }

      telemetryM.addData("dist geometrica", dist);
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
