package org.firstinspires.ftc.teamcode.teleOps.debug;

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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Drawing;

import java.util.List;

@TeleOp
@Configurable
public class Test extends LinearOpMode {
   public static double turretSpeed = 0;
   public static double rampPos = 0;
   public static double turretPos = 0.5;
   
   //localizare
   double dist;
   //coord hive 1
   public static double hive1xD = 78;
   public static double hive1yD = 60;
   
   public static double hive1x = 85;
   public static double hive1y = 60;
   
   public static double hive1xS = 94;
   public static double hive1yS = 60;
   //coord hive 2
   public static double hive2xD = 78;
   public static double hive2yD = 84;
   
   public static double hive2x = 85;
   public static double hive2y = 84;
   
   public static double hive2xS = 94;
   public static double hive2yS = 84;
   private static double angle = -1;
   
   //valori PIDF tureta
   public static double kP = 0.001;
   public static double kI = 0;
   public static double kD = 0;
   public static double kF = 0.000471;
   
   //idle intake speeds
   public static double idleInt = 0;
   
   //lopata pozitii
   public static double rest = 0;
   public static double flower = 0;
   public static double lopataPos = 0.3;
   
   //camera pozitii
   public static double hive = 0.1;
   public static double balls = 0.34;
   public static double camPos = 0;
   
   public void runOpMode() throws InterruptedException {
      TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
      
      DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "stangaFata");
      DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "dreaptaFata");
      DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "stangaSpate");
      DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "dreaptaSpate");
      DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
      DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "transfer");
      DcMotorEx turret = hardwareMap.get(DcMotorEx.class, "turret");
      DcMotorEx turret2 = hardwareMap.get(DcMotorEx.class, "turret2");
      
      ServoImplEx rampaAng = hardwareMap.get(ServoImplEx.class, "rampAng");
      ServoImplEx turretAng = hardwareMap.get(ServoImplEx.class, "turretAng");
      ServoImplEx turretAng2 = hardwareMap.get(ServoImplEx.class, "turretAng2");
      ServoImplEx lopata = hardwareMap.get(ServoImplEx.class, "lopata");
      ServoImplEx camera = hardwareMap.get(ServoImplEx.class, "cum");
      
      VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
      
      Follower follower;
      Drawing.init();
      
      follower = Constants.create(hardwareMap);
      follower.setPose(new Pose(144 - 8.5, 0 + 8.5, Math.toRadians(90)));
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
      boolean lookState = false;
      double turretRampTime = 0;
      
      Gamepad currentGamepad1 = new Gamepad();
      Gamepad currentGamepad2 = new Gamepad();
      
      Gamepad previousGamepad1 = new Gamepad();
      Gamepad previousGamepad2 = new Gamepad();
      
      List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
      
      for(LynxModule hub : allHubs)
         hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
      
      waitForStart();
      
      while(opModeIsActive() && !isStopRequested()) {
         for(LynxModule hub : allHubs)
            hub.clearBulkCache();
         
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
         follower.manual(
            -gamepad1.left_stick_y,
            -gamepad1.left_stick_x,
            -gamepad1.right_stick_x
         );
         
         rampaAng.setPosition(Math.clamp(rampPos, 0, 0.74));
         lopata.setPosition(lopataPos);
         camera.setPosition(camPos);
         if(!lookState) {
            turretAng.setPosition(0.5);
            turretAng2.setPosition(0.5);
         }
         
         //pozitia catre care tinteste in functie de coordonata
         double hiveX = 72, hiveY = 72;
         
         if(pose.y() < 72) {
            if(pose.x() > 107.5) {
               hiveX = hive1xD;
               hiveY = hive1yD;
            }else if(pose.x() <= 107.5 && pose.x() >= 59.5) {
               hiveX = hive1x;
               hiveY = hive1y;
            }else if (pose.x() < 59.5) {
               hiveX = hive1xS;
               hiveY = hive1yS;
            }
         } else {
            if(pose.x() > 107.5) {
               hiveX = hive2xD;
               hiveY = hive2yD;
            }else if(pose.x() >= 59.5 && pose.x() <= 107.5) {
               hiveX = hive2x;
               hiveY = hive2y;
            }else if (pose.x() < 59.5) {
               hiveX = hive2xS;
               hiveY = hive2yS;
            }
         }
         
         //distanta
         if(pose.y() < 72)
            dist = Math.hypot(hive1x - pose.x(), hive1y - pose.y());
         else
            dist = Math.hypot(hive2x - pose.x(), hive2y - pose.y());
         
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
            transfer.setPower(0);
         
         if(previousGamepad1.y && !currentGamepad1.y) {
            transferState = false;
            transferStateR = !transferStateR;
         }
         if(transferStateR)
            transfer.setPower(-1);
         else if(!transferState)
            transfer.setPower(0);
         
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
            controller.setPIDF(kP, kI, kD, kF);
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

         //modif unghi rampa
         if(previousGamepad1.dpad_up && !currentGamepad1.dpad_up)
            rampPos += 0.01;
         if(previousGamepad1.dpad_down && !currentGamepad1.dpad_down)
            rampPos -= 0.01;

         //turn to hive
         if(currentGamepad1.touchpad && !previousGamepad1.touchpad)
            lookState = !lookState;
         if(lookState) {
            //unghiul dintre robot si hive
            angle = Math.toDegrees(Math.atan2(hiveY - pose.y(), hiveX - pose.x()));

            //convertire din unghi de la robot in unghi de tureta
            angle = AngleUnit.normalizeDegrees(angle - Math.toDegrees(pose.heading()) - 180);
            
            //convertire in pozitie de servo (pos initial + unghi/nr total de grade)
            turretPos = 0.5 + angle / 240;

            turretAng.setPosition(Math.clamp(turretPos, 0, 1));
            turretAng2.setPosition(Math.clamp(turretPos, 0, 1));
            
            Drawing.drawPoint(hiveX, hiveY);
         }
         
         //telemetry
         panelsTelemetry.addData("x", pose.x());
         panelsTelemetry.addData("y", pose.y());
         panelsTelemetry.addData("heading", Math.toDegrees(pose.heading()));
         panelsTelemetry.addData("angle", angle);
         panelsTelemetry.addData("turret ramp time (s)", turretAtTarget ? turretRampTime : "ramping...");
         panelsTelemetry.addData("ramp angle", rampPos);
         panelsTelemetry.addData("turretSpeed", turretSpeed);
         panelsTelemetry.addData("viteza tureta", turret.getVelocity());
         panelsTelemetry.addData("turretState", turretState);
         panelsTelemetry.addData("TurretPos", turretPos);
         panelsTelemetry.addData("dist", dist);
         panelsTelemetry.update(telemetry);
      }
   }
}
