package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

public class Spit extends CommandBase {
   private final IntakeSubsystem intake;
   
   public Spit(IntakeSubsystem intake) {
      this.intake = intake;
      addRequirements(intake);
   }
   
   @Override
   public void execute() {
      intake.setPowInt(-0.8);
      intake.setPowTrans(-0.8);
   }
   
   @Override
   public void end(boolean interrupted) { intake.stop(); }
}
