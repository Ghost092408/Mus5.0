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

@Autonomous(name = "ParkRed", group = "Autonomous")
public class ParkRed extends LinearOpMode {
   private Follower follower;
   
   private final PoseFactory poseFactory = PoseFactory.degrees().mirrorAroundPoint(70.75, 70.75);
   
   private final Pose start = poseFactory.of(132.455, 10.4865, 90);
   private final Pose forwardEnd = poseFactory.of(132.455, 18.1324, 90);
   
   public Command autoRoutine() {
      return sequential(
         follow(follower, forward())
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
   
   public Path forward() {
      return Paths.line(start, forwardEnd).linear(start, forwardEnd);
   }
}