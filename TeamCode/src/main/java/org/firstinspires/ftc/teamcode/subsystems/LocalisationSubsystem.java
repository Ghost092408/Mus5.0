package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.pedro.Drawing.ROBOT_RADIUS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.TestTureta.flightTime;
import static java.lang.Math.abs;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class LocalisationSubsystem extends SubsystemBase {
   private final Follower follower;
   
   boolean hive2 = false;
   
   double hiveX;
   double hiveY;
   
   double aimX;
   double aimY;
   
   public LocalisationSubsystem(HardwareMap hardwareMap) {
      follower = Constants.create(hardwareMap);
   }
   
   @Override
   public void periodic() { follower.update(); }
   
   public Follower getFollower() { return follower; }
   
   public void setHive() {
      hive2 = follower.pose().y() >= 72;
      
      hiveX = !hive2 ? hive1x : hive2x;
      hiveY = !hive2 ? hive1y : hive2y;
   }
   
   public double getDistHive() {
      Pose pose = follower.pose();
      
      aimX = hiveX;
      aimY = hiveY;
      
      Velocity viteza = follower.velocity();
      aimX -= viteza.vx * flightTime;
      aimY -= viteza.vy * flightTime;
      
      return Math.hypot(aimX - pose.x(), aimY - pose.y());
   }
   
   public double getAngle () {
      Pose pose = follower.pose();
      
      double x = pose.x();
      double y = pose.y();
      
      aimX -= ROBOT_RADIUS;
      aimY -= ROBOT_RADIUS;
      
      return Math.toDegrees(Math.atan2(aimY - y, aimX - x));
   }
}