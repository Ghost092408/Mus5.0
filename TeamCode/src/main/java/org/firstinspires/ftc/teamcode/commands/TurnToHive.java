package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.headingTolerance;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yC;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;

public class TurnToHive extends CommandBase {
   private final LocalisationSubsystem localisation;
   private final Follower follower;
   private TurnToCommand turnCommand;
   
   private TelemetryManager telemetryM;
   
   public TurnToHive (Follower follower, LocalisationSubsystem localisation){
      this.follower = follower;
      this.localisation = localisation;
   }
   
   @Override
   public void initialize() {
      telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
      
      Pose pose = follower.pose();
      
      double x = (pose.x() < 72) ? hive1xC : hive2xC;
      double y = (pose.x() < 72) ? hive1yC : hive2yC;
      
      double targetAngle = localisation.getAngle(x, y);
      
      turnCommand = new TurnToCommand(follower, targetAngle, AngleUnit.DEGREES)
         .setHeadingTolerance(headingTolerance, AngleUnit.DEGREES);
      turnCommand.initialize();
   }
   
   @Override
   public void execute() {
      if (turnCommand != null) {
         turnCommand.execute();
      }
   }
   
   @Override
   public void end (boolean interrupted) {
      if (turnCommand.isFinished()) {
         turnCommand.end(interrupted);
      }
   }
}
