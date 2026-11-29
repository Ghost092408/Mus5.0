package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.LopataSubsystem;

public class GetFlower extends CommandBase {
   private final LopataSubsystem lopata;
   
   Follower follower;
   
   private TelemetryManager telemetryM;
   
   public GetFlower(LopataSubsystem lopata){
      this.lopata = lopata;
   }
   
   @Override
   public void initialize() {
      telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
   }
   
   @Override
   public void execute() {
      lopata.lower();
   }
   
   @Override
   public void end(boolean interrupted) {
      lopata.raise();
   }
}
