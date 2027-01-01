package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yS;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class LocalisationSubsystem extends SubsystemBase {
   private final Follower follower;
   
   public LocalisationSubsystem(HardwareMap hardwareMap) {
      follower = Constants.create(hardwareMap);
   }
   
   @Override
   public void periodic() { follower.update(); }
   
   public Follower getFollower() { return follower; }
   
   public double getDistHive() {
      Pose pose = follower.pose();
      
      if(pose.y() < 72)
         return Math.hypot(hive1x - pose.x(), hive1y - pose.y());
      else
         return Math.hypot(hive2x - pose.x(), hive2y - pose.y());
   }
   
   public double getAngle () {
      Pose pose = follower.pose();
      
      double aimX = 72, aimY = 72, angle;
      
      if(pose.y() < 72) {
         if(pose.x() > 107.5) {
            aimX = hive1xD;
            aimY = hive1yD;
         }else if(pose.x() <= 107.5 && pose.x() >= 59.5) {
            aimX = hive1x;
            aimY = hive1y;
         }else if (pose.x() < 59.5) {
            aimX = hive1xS;
            aimY = hive1yS;
         }
      } else {
         if(pose.x() > 107.5) {
            aimX = hive2xD;
            aimY = hive2yD;
         }else if(pose.x() >= 59.5 && pose.x() <= 107.5) {
            aimX = hive2x;
            aimY = hive2y;
         }else if (pose.x() < 59.5) {
            aimX = hive2xS;
            aimY = hive2yS;
         }
      }
      
      angle = Math.toDegrees(Math.atan2(aimY - pose.y(), aimX - pose.x()));
      
      return AngleUnit.normalizeDegrees(angle - Math.toDegrees(pose.heading()) - 180);
   }
}