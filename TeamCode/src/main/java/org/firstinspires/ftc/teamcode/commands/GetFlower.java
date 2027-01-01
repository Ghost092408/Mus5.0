package org.firstinspires.ftc.teamcode.commands;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LopataSubsystem;

public class GetFlower extends CommandBase {
   private final LopataSubsystem lopata;
   
   public GetFlower(LopataSubsystem lopata) { this.lopata = lopata; }
   
   @Override
   public void initialize() { lopata.lower(); }
   
   @Override
   public void end(boolean interrupted) { lopata.raise(); }
}
