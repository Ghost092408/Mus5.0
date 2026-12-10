package org.firstinspires.ftc.teamcode.teleOps.debug;

import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.flower;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.idleInt;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.headingTolerance;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.lopataPos;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.rest;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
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
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Drawing;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import java.util.List;

@TeleOp
@Configurable
public class TestTureta extends LinearOpMode {
   public static double turretSpeed = 0;
   public static double rampPos = 0.105;
   
   //filmati in slow-mo ca sa va dati seama cat dureaza sa intre bilele in cos (sec)
   //daca bilele merg prea in fata atunci creste variabila, invers scade
   public static double flightTime = 0;
   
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
      ServoImplEx turetAng = hardwareMap.get(ServoImplEx.class, "turretAng");
      ServoImplEx lopata = hardwareMap.get(ServoImplEx.class, "lopata");
      
      VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
      
      Follower follower;
      Drawing.init();
      
      //setare pozitie dupa auto + convertire
      follower = Constants.create(hardwareMap);
      if (PoseStorage.pose != null)
         follower.setPose(PoseStorage.pose);
      else
         follower.setPose(new Pose(133.5, 9.8, Math.toRadians(90)));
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
      transfer.setDirection(DcMotorSimple.Direction.REVERSE);
      turret.setDirection(DcMotorSimple.Direction.REVERSE);
      turret2.setDirection(DcMotorSimple.Direction.REVERSE);
      
      turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
      turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
      turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
      turret2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
      
      boolean intakeState = false;
      boolean transferState = false;
      boolean intakeRState = false;
      boolean turretState = false;
      boolean turretAtTarget = false;
      boolean drivingState = true;
      boolean lookState = false;
      boolean autoTurretState = true;
      boolean lopataState = false;
      double turretRampTime = 0;
      double dist;
      double angle = 0;
      
      Gamepad currentGamepad1 = new Gamepad();
      Gamepad currentGamepad2 = new Gamepad();
      
      Gamepad previousGamepad1 = new Gamepad();
      Gamepad previousGamepad2 = new Gamepad();
      
      List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
      
      for(LynxModule hub : allHubs) {
         hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
      }
      
      CommandScheduler.getInstance().reset();
      
      waitForStart();
      
      //resetare pozitie din auto pentru urmatorul meci
      if (opModeIsActive())
         PoseStorage.pose = null;
      
      while(opModeIsActive() && !isStopRequested()) {
         for(LynxModule hub : allHubs)
            hub.clearBulkCache();
         
         CommandScheduler.getInstance().run();
         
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
         if (previousGamepad1.touchpad && !currentGamepad1.touchpad)
            drivingState = !drivingState;
         
         if (drivingState)
            follower.manual(
               -gamepad1.left_stick_y,
               -gamepad1.left_stick_x,
               -gamepad1.right_stick_x
            );
         
         //tine tureta in fata robotului cand nu e folosita
         if(!turretState)
            turetAng.setPosition(0.5);
         
         //relocalizare
         if (previousGamepad1.dpad_up && !currentGamepad1.dpad_up) {
            follower.setPose(new Pose(135, 9, Math.toRadians(90)));
            sleep(200);
         }
         if(previousGamepad1.dpad_left && !currentGamepad1.dpad_left){
            //blue
            //cadran 1
            if(pose.x() > 72 && pose.y() < 72) {
               follower.setPose(new Pose(135, 9, Math.toRadians(90)));
               sleep(200);
            }
            //cadran 2
            if(pose.x() > 72 && pose.y() > 72) {
               follower.setPose(new Pose(135, 135, Math.toRadians(-90)));
               sleep(200);
            }
            //red
            //cadran 3
            if(pose.x() < 72 && pose.y() < 72) {
               follower.setPose(new Pose(135, 135, Math.toRadians(-90)));
               sleep(200);
            }
            //cadran 4
            if(pose.x() < 72 && pose.y() > 72) {
               follower.setPose(new Pose(135, 9, Math.toRadians(90)));
               sleep(200);
            }
         }
         
         //distanta pana la hive + compensare miscare
         double hiveX, hiveY;
         if(pose.y() < 72) {
            hiveX = hive1x;
            hiveY = hive1y;
         } else {
            hiveX = hive2x;
            hiveY = hive2y;
         }
         
         Velocity vel = follower.velocity();
         double aimX = hiveX - vel.vx * flightTime;
         double aimY = hiveY - vel.vy * flightTime;
         
         dist = Math.hypot(aimX - pose.x(), aimY - pose.y());
         
         //intake
         if(previousGamepad1.a && !currentGamepad1.a) {
            intakeRState = false;
            intakeState = !intakeState;
         }
         if(intakeState)
            intake.setPower(1);
         else if(!intakeRState)
            intake.setPower(idleInt);
         
         //transfer
         if(transferState)
            transfer.setPower(1);
         else if(!intakeRState)
            transfer.setPower(0);
         
         //reverse intake & transfer
         if(previousGamepad1.b && !currentGamepad1.b) {
            intakeState = false;
            transferState = false;
            intakeRState = !intakeRState;
         }
         if(intakeRState) {
            intake.setPower(-0.8);
            transfer.setPower(-0.8);
         }
         
         //lopata
         if(previousGamepad1.dpad_down && !currentGamepad1.dpad_down)
            lopataState = !lopataState;
         if(lopataState)
            lopata.setPosition(flower);
         else
            lopata.setPosition(rest);
         
         //lansare auto
         if(previousGamepad1.left_stick_button && !currentGamepad1.left_stick_button)
            autoTurretState = !autoTurretState;
         if(autoTurretState) {
            if(currentGamepad1.right_trigger > 0.5) {
               if(!turretState) {
                  double turretTolerance = 25;
                  controller.setTolerance(turretTolerance);
                  controller.reset();
                  turretTimer.reset();
                  turretAtTarget = false;
               }
               
               drivingState = false;
               lookState = true;
               turretState = true;
               
               if(turretAtTarget)
                  transferState = true;
            }else {
               drivingState = true;
               lookState = false;
               turretState = false;
               transferState = false;
            }
            
            //tureta
            if(turretState) {
               // LUT: distanta -> viteza.
               turretSpeed = 1296.06123 * Math.pow(1.00326, dist);
               
               //  LUT: viteza -> pozitia rampei.
               rampPos = 0.000978596 * turretSpeed - 1.28736;
               
               if(!controller.atSetPoint()) controller.setPIDF(kP, kI, kD, kF);
               else controller.setPIDF(0, 0, 0, kF);
               turret.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());
               turret2.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());
               
               rampaAng.setPosition(Math.clamp(rampPos, 0.105, 0.5));
               
               //ramp-up timer: marks the moment the flywheel first reaches target speed
               if(!turretAtTarget && controller.atSetPoint()) {
                  turretRampTime = turretTimer.seconds();
                  turretAtTarget = true;
               }
            } else {
               turret.setPower(0);
               turret2.setPower(0);
            }
            
            //turn to hive
            if(lookState) {
               angle = Math.toDegrees(Math.atan2(aimY - pose.y(), aimX - pose.x()));
               Drawing.drawPoint(hiveX, hiveY);
               Drawing.drawPoint(aimX, aimY);
               
               //convertire din unghi de la robot in unghi de tureta
               angle = AngleUnit.normalizeDegrees(angle - Math.toDegrees(pose.heading()));
               
               //convertire in pozitie de servo
               double turretPos = 0.5 + angle / 360;
               if(turretPos < 0) turretPos += 1;
               if(turretPos > 1) turretPos -= 1;
               
               turetAng.setPosition(Math.clamp(turretPos, 0, 1));
            }
         }else {
            if(previousGamepad1.right_trigger > 0.5) {
               double turretTolerance = 25;
               controller.setTolerance(turretTolerance);
               
               turretSpeed = 1500;
               rampPos = 0.000978596 * turretSpeed - 1.28736;
               
               if(!controller.atSetPoint()) controller.setPIDF(kP, kI, kD, kF);
               else controller.setPIDF(0, 0, 0, kF);
               turret.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());
               turret2.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());
               
               rampaAng.setPosition(Math.clamp(rampPos, 0.105, 0.5));
               
               if(!turretAtTarget && controller.atSetPoint()) {
                  turretRampTime = turretTimer.seconds();
                  turretAtTarget = true;
               }
               
               if(turretAtTarget)
                  transferState = true;
            }else {
               turret.setPower(0);
               turret2.setPower(0);
               transferState = false;
            }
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
         panelsTelemetry.addData("lopata: ", lopataState);
         panelsTelemetry.addData("lopataPos: ", lopataPos);
         panelsTelemetry.addData("auto: ", autoTurretState);
         panelsTelemetry.update(telemetry);
      }
   }
}
