package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.bylazar.field.Style;
import com.pedropathing.math.Pose;

import java.util.ArrayList;
import java.util.List;

public class Drawing {
   public static final double ROBOT_RADIUS = 7.87;
   private static final double TRAIL_STEP = 0.25;
   private static final int MAX_TRAIL = 400;
   
   private static final FieldManager field = PanelsField.INSTANCE.getField();
   private static final Style robotLook = new Style("", "#3F51B5", 0.75);
   private static final Style trailLook = new Style("", "#4CAF50", 0.75);
   private static final List<Pose> trail = new ArrayList<>();
   
   public static void init() {
      field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
      trail.clear();
   }
   
   public static void draw(Pose pose) {
      if (trail.isEmpty() || trail.get(trail.size() - 1).distance(pose) > TRAIL_STEP) {
         trail.add(pose);
         if (trail.size() > MAX_TRAIL) trail.remove(0);
      }
      
      field.setStyle(trailLook);
      for (int i = 0; i < trail.size() - 1; i++) {
         field.moveCursor(trail.get(i).x(), trail.get(i).y());
         field.line(trail.get(i + 1).x(), trail.get(i + 1).y());
      }
      
      field.setStyle(robotLook);
      field.moveCursor(pose.x(), pose.y());
      field.circle(ROBOT_RADIUS);
      field.line(pose.x() + ROBOT_RADIUS * Math.cos(pose.heading()), pose.y() + ROBOT_RADIUS * Math.sin(pose.heading()));
      
      field.update();
   }
   
   public static void drawPoint(double x, double y) {
      field.setStyle(robotLook);
      field.moveCursor(x, y);
      field.circle(1);
   }
}