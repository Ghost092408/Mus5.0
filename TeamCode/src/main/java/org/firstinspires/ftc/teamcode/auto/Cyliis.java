package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Cyliis", group = "Autonomous")
public class Cyliis extends LinearOpMode {
   private Follower follower;
   
   private final PoseFactory poseFactory = PoseFactory.degrees();
   
   private final Pose start = poseFactory.of(78.5953, 10.1253, 90);
   private final Pose path1 = poseFactory.of(84.0763, 20.3399, 90);
   private final Pose point2Start = poseFactory.of(84.0763, 20.3399, 90);
   private final Pose point2 = poseFactory.of(129.8626, 45.4542, 180);
   
   public Command autoRoutine() {
      return sequential(
         follow(follower, path1()),
         follow(follower, path2())
      
      );
   }
   
   @Override
   public void runOpMode() {
      Scheduler.reset();
      
      follower = Constants.create(hardwareMap);
      follower.setPose(start);
      follower.update();
      
      waitForStart();
      schedule(autoRoutine());
      
      while (opModeIsActive()) {
         follower.update();
         Scheduler.execute();
         telemetry.addData("x", follower.pose().x());
         telemetry.addData("y", follower.pose().y());
         telemetry.addData("heading", follower.pose().heading());
         telemetry.update();
      }
   }
   
   public Path path1() {
      return Paths.line(start, path1).constant(path1);
   }
   
   public Path path2() {
      return Paths.line(point2Start, point2).linear(point2Start, point2);
   }
}