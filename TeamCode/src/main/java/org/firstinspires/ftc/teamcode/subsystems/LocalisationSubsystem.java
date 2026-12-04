package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.pedro.Drawing.ROBOT_RADIUS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;
import static java.lang.Math.abs;
import static java.lang.Math.atan;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class LocalisationSubsystem extends SubsystemBase {
   private final Follower follower;
   
   boolean hive2 = false;
   
   public LocalisationSubsystem(HardwareMap hardwareMap) {
      follower = Constants.create(hardwareMap);
   }
   
   @Override
   public void periodic() {
      follower.update();
   }
   
   public Follower getFollower() { return follower; }
   
   public void setHive() {
      Pose p = follower.pose();
      Pose pose = new Pose(p.y(), 135 - p.x(), p.heading() - Math.PI / 2);
      
      hive2 = !(pose.x() < 72);
   }
   
   public double getDistHive(){
      Pose p = follower.pose();
      Pose pose = new Pose(p.y(), 135 - p.x(), p.heading() - Math.PI / 2);
      
      double x1 = pose.x();
      double y1 = pose.y();
      
      double x2 = !hive2 ? hive1xC : hive2xC;
      double y2 = !hive2 ? hive1yC : hive2yC;
      
      return Math.sqrt((x2-x1) * (x2-x1) + (y2-y1) * (y2-y1));
   }
   
   public double getAngle (double x2, double y2) {
      Pose p = follower.pose();
      Pose pose = new Pose(p.y(), 135 - p.x(), p.heading() - Math.PI / 2);
      
      double x1 = pose.x();
      double y1 = pose.y();
      
      x2 -= ROBOT_RADIUS;
      y2 -= ROBOT_RADIUS;
      
      return Math.toDegrees(Math.atan2(y2 - y1, x2 - x1));
   }
}