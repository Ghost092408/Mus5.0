package org.firstinspires.ftc.teamcode.teleOps.debug;

import static org.firstinspires.ftc.teamcode.pedro.Drawing.ROBOT_RADIUS;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.pedroCommand.TurnToCommand;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Drawing;

import java.util.List;

@TeleOp
@Configurable
public class Test extends LinearOpMode {
   public static double turretSpeed = 0;
   public static double rampPos = 0.105;
   
   //test localizare
   double dist;
   public static double headingTolerance = 2;
   //coord hive1
   //medium
   public static double hive1xM = 60 - ROBOT_RADIUS;
   public static double hive1yM = 59 - ROBOT_RADIUS;
   //center
   public static double hive1xC = 60 - ROBOT_RADIUS;
   public static double hive1yC = 59 - ROBOT_RADIUS;
   //far
   public static double hive1xF = 60 - ROBOT_RADIUS;
   public static double hive1yF = 59 - ROBOT_RADIUS;
   
   //coord hive2
   //medium
   public static double hive2xM = 60 - ROBOT_RADIUS;
   public static double hive2yM = 59 - ROBOT_RADIUS;
   //center
   public static double hive2xC = 84 - ROBOT_RADIUS;
   public static double hive2yC = 59 - ROBOT_RADIUS;
   //far
   public static double hive2xF = 60 - ROBOT_RADIUS;
   public static double hive2yF = 59 - ROBOT_RADIUS;
   private static double angle = -1;
   
   //valori PIDF tureta
   public static double kP = 0.0007;
   public static double kI = 0;
   public static double kD = 0;
   public static double kF = 0.00041668;
   
   //idle intake speeds
   public static double idleInt = 0.3;
   public static double idleTrans = -0.3;
   
   //lopata pozitii
   public static double rest = 0;
   public static double flower = 0.125;
   public static double lopataPos = 0;
   
   public void runOpMode() throws InterruptedException {
      TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
      
      Command turnCommand = null;
      
      DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "stangaFata");
      DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "dreaptaFata");
      DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "stangaSpate");
      DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "dreaptaSpate");
      DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
      DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "transfer");
      DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");
      DcMotorEx turret2 = hardwareMap.get(DcMotorEx.class, "turret2");
      
      ServoImplEx rampaAng = hardwareMap.get(ServoImplEx.class, "rampAng");
      ServoImplEx lopata = hardwareMap.get(ServoImplEx.class, "lopata");
      
      VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
      
      Follower follower;
      Drawing.init();
      
      follower = Constants.create(hardwareMap);
      follower.setPose(new Pose(0, 0));
      follower.update();
      
      PIDFController controller = new PIDFController(kP, kI, kD, kF);
      ElapsedTime turretTimer = new ElapsedTime();
      
      frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
      frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
      backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
      backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
      
      frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
      backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
      backRight.setDirection(DcMotorSimple.Direction.REVERSE);
      turret.setDirection(DcMotorSimple.Direction.REVERSE);
      turret2.setDirection(DcMotorSimple.Direction.REVERSE);
      
      turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
      turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
      turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
      turret2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
      
      boolean intakeState = false;
      boolean intakeStateR = false;
      boolean transferState = false;
      boolean transferStateR = false;
      boolean turretState = false;
      boolean turretAtTarget = false;
      boolean drivingState = true;
      boolean lookState = false;
      boolean lopataState = false;
      double turretRampTime = 0;
      
      Gamepad currentGamepad1 = new Gamepad();
      Gamepad currentGamepad2 = new Gamepad();
      
      Gamepad previousGamepad1 = new Gamepad();
      Gamepad previousGamepad2 = new Gamepad();
      
      List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
      
      for(LynxModule hub : allHubs) {
         hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
      }
      
      waitForStart();
      
      while(opModeIsActive() && !isStopRequested()) {
         for(LynxModule hub : allHubs) {
            hub.clearBulkCache();
         }
         
         //odometrie
         follower.update();
         Pose pose = follower.pose();
         Drawing.draw(follower.pose());
         
         // Store gamepad values from the previous loop iteration
         previousGamepad1.copy(currentGamepad1);
         previousGamepad2.copy(currentGamepad2);
         
         // Store gamepad values from this loop iteration
         currentGamepad1.copy(gamepad1);
         currentGamepad2.copy(gamepad2);
         
         //sistem de miscare
         double y = -gamepad1.left_stick_y;
         double x = gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
         double rx = gamepad1.right_stick_x;
         
         double denominator = Math.max(Math.abs(y)+Math.abs(x)+Math.abs(rx), 1);
         double frontLeftPower = (y+x+rx)/denominator;
         double backLeftPower = (y-x+rx)/denominator;
         double frontRightPower = (y-x-rx)/denominator;
         double backRightPower = (y+x-rx)/denominator;
         
         //miscare
         if(previousGamepad1.touchpad && !currentGamepad1.touchpad)
            drivingState = !drivingState;
         if(drivingState && !lookState) {
            frontLeft.setPower(frontLeftPower);
            backLeft.setPower(backLeftPower);
            frontRight.setPower(frontRightPower);
            backRight.setPower(backRightPower);
         }
         
         rampaAng.setPosition(Math.clamp(rampPos, 0.105, 0.5));
         lopata.setPosition(lopataPos);
         
         //distanta pana la hive
         if(pose.x() < 72)
            dist = Math.sqrt((hive1xC-pose.x())*(hive1xC-pose.x())+(hive1yC-pose.y())*(hive1yC-pose.y()));
         else
            dist = Math.sqrt((hive2xC-pose.x())*(hive2xC-pose.x())+(hive2yC-pose.y())*(hive2yC-pose.y()));
         
         //intake
         if(previousGamepad1.a && !currentGamepad1.a) {
            intakeStateR = false;
            intakeState = !intakeState;
         }
         if(intakeState)
            intake.setPower(1);
         else if(!intakeStateR)
            intake.setPower(idleInt);
         
         if(previousGamepad1.b && !currentGamepad1.b) {
            intakeState = false;
            intakeStateR = !intakeStateR;
         }
         if(intakeStateR)
            intake.setPower(-1);
         else if(!intakeState)
            intake.setPower(idleInt);
         
         //transfer
         if(previousGamepad1.x && !currentGamepad1.x) {
            transferStateR = false;
            transferState = !transferState;
         }
         if(transferState)
            transfer.setPower(1);
         else if(!transferStateR)
            transfer.setPower(idleTrans);
         
         if(previousGamepad1.y && !currentGamepad1.y) {
            transferState = false;
            transferStateR = !transferStateR;
         }
         if(transferStateR)
            transfer.setPower(-1);
         else if(!transferState)
            transfer.setPower(idleTrans);
         
//         //lopata
//         if(previousGamepad1.dpad_down && !currentGamepad1.dpad_down)
//            lopataState = !lopataState;
//         if(lopataState)
//            lopata.setPosition(flower);
//         else
//            lopata.setPosition(rest);
         
         //turret
         if(previousGamepad1.right_bumper && !currentGamepad1.right_bumper) {
            double turretTolerance = 25;
            controller.setTolerance(turretTolerance);
            
            turretState = !turretState;
            controller.reset();
            if(turretState) {
               turretTimer.reset();
               turretAtTarget = false;
            }
         }
         if(turretState) {
            if(!controller.atSetPoint()) controller.setPIDF(kP, kI, kD, kF);
            else controller.setPIDF(0, 0, 0, kF);
            turret.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());
            turret2.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());
            
            //ramp-up timer: marks the moment the flywheel first reaches target speed
            if(!turretAtTarget && controller.atSetPoint()) {
               turretRampTime = turretTimer.seconds();
               turretAtTarget = true;
            }
         } else {
            turret.setPower(0);
            turret2.setPower(0);
         }
         
         //modif viteza
         if(previousGamepad1.dpad_right && !currentGamepad1.dpad_right)
            turretSpeed += 20;
         if(previousGamepad1.dpad_left && !currentGamepad1.dpad_left)
            turretSpeed -= 20;

         //modif unghi
         if(previousGamepad1.dpad_up && !currentGamepad1.dpad_up)
            rampPos += 0.01;
         if(previousGamepad1.dpad_down && !currentGamepad1.dpad_down)
            rampPos -= 0.01;
         
         //turn to hive
         if(currentGamepad1.touchpad && !previousGamepad1.touchpad)
            lookState = !lookState;
         if(lookState) {
            if(pose.x() < 72) {
               angle = Math.toDegrees(Math.atan2(hive1yC-pose.y(), hive1xC-pose.x()));
               Drawing.drawPoint(hive1xC, hive1yC);
            } else {
               angle = Math.toDegrees(Math.atan2(hive2yC-pose.y(), hive2xC-pose.x()));
               Drawing.drawPoint(hive2xC, hive2yC);
            }
            
            angle = angle > 180 ? angle - 180 : 360 - (180 - angle);
            
            if(turnCommand == null) {
               turnCommand = new TurnToCommand(follower, angle, AngleUnit.DEGREES)
                  .setHeadingTolerance(headingTolerance, AngleUnit.DEGREES);
               CommandScheduler.getInstance().schedule(turnCommand);
            }
         }else {
            if(turnCommand != null) {
               turnCommand.cancel();
               turnCommand = null;
            }
            follower.stop();
         }
         
         //telemetry
         panelsTelemetry.addData("x: ", pose.x());
         panelsTelemetry.addData("y: ", pose.y());
         panelsTelemetry.addData("heading: ", Math.toDegrees(pose.heading()));
         panelsTelemetry.addData("angle: ", angle);
         panelsTelemetry.addData("turret ramp time (s): ", turretAtTarget ? turretRampTime : "ramping...");
         panelsTelemetry.addData("ramp angle", rampPos);
         panelsTelemetry.addData("turretSpeed: ", turretSpeed);
         panelsTelemetry.addData("viteza tureta: ", turret.getVelocity());
         panelsTelemetry.addData("dist: ", dist);
         panelsTelemetry.update(telemetry);
      }
   }
}
