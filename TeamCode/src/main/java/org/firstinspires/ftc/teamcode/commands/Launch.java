package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.headingTolerance;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public class Launch extends CommandBase {
   private final IntakeSubsystem intake;
   private final TurretSubsystem turret;
   private final LocalisationSubsystem localisation;
   
   private final Follower follower;
   
   private TelemetryManager telemetryM;
   private TurnToCommand turnCommand;
   
   public Launch(TurretSubsystem turret, IntakeSubsystem intake, LocalisationSubsystem localisation, Follower follower) {
      this.follower = follower;
      this.intake = intake;
      this.turret = turret;
      this.localisation = localisation;
   }
   
   @Override
   public void initialize() {
      telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();
      
      Pose pose = follower.pose();
      double x = (pose.x() < 72) ? hive1xC : hive2xC;
      double y = (pose.x() < 72) ? hive1yC : hive2yC;
      
      turnCommand = new TurnToCommand(follower, localisation.getAngle(x, y), AngleUnit.DEGREES)
         .setHeadingTolerance(headingTolerance, AngleUnit.DEGREES);
      turnCommand.initialize();
   }
   
   @Override
   public void execute() {
      turnCommand.execute();
      
      turret.setSpeed(localisation.getDistHive());
      turret.setAngle(turret.getSpeed());
      
      if (turret.atSpeed())
         intake.setPowTrans(1);
      
      telemetryM.addData("dist", localisation.getDistHive());
      telemetryM.addData("x", follower.pose().x());
      telemetryM.addData("y", follower.pose().y());
      telemetryM.addData("target: ", turret.getSpeed());
      telemetryM.addData("viteza: ", turret.getVelocity());
   }
   
   @Override
   public void end(boolean interrupted) {
      turret.stop();
      intake.stop();
   }
}
