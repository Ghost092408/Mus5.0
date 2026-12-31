package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Angle;

@Configurable
public class FilteredLocalizer implements Localizer {
   public static double maxJump = 10;
   public static double maxTurn = 60;
   public static int maxRejected = 5;
   
   private final Localizer odometry;
   private MotionState last;
   private int rejected = 0;
   
   public FilteredLocalizer(Localizer odometry) {
      this.odometry = odometry;
      last = odometry.state();
   }
   
   private boolean isValid(Pose current, Pose previous) {
      double turn = Angle.smallestDifference(current.heading(), previous.heading());
      return current.distance(previous) < maxJump && turn < Math.toRadians(maxTurn);
   }
   
   @Override
   public void update() {
      odometry.update();
      
      if (isValid(odometry.pose(), last.pose())) {
         last = odometry.state();
         rejected = 0;
      } else {
         rejected++;
         if (rejected >= maxRejected) {
            setPose(last.pose());
         }
      }
   }
   
   @Override
   public MotionState state() {
      return last;
   }
   
   @Override
   public void setPose(Pose pose) {
      odometry.setPose(pose);
      last = last.withPose(pose);
      rejected = 0;
   }
   
   @Override
   public void reset() {
      odometry.reset();
      odometry.update();
      last = odometry.state();
      rejected = 0;
   }
}