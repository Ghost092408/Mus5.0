package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Configurable
public class TurretSubsystem {
   private final Follower follower;
   
   private final MotorEx flywheel;
   private final MotorEx flywheel2;
   
   private final ServoEx limba;
   private final ServoEx turretAng;
   private final ServoEx turretAng2;
   
   VoltageSensor battery;
   
   public double targetVelocity = 0;
   public double rampPos = 0;
   
   //schimbat valori din test
   PIDFController controller = new PIDFController(kP, kI, kD, kF);
   
   public TurretSubsystem(HardwareMap hardwareMap) {
      follower = Constants.create(hardwareMap);
      
      flywheel = new MotorEx(hardwareMap, "turret");
      flywheel2 = new MotorEx(hardwareMap, "turret2");
      
      limba = new ServoEx(hardwareMap, "rampAng");
      turretAng = new ServoEx(hardwareMap, "turretAng");
      turretAng2 = new ServoEx(hardwareMap, "turretAng2");
      
      battery = hardwareMap.voltageSensor.iterator().next();
      
      flywheel.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
      
      flywheel.setRunMode(Motor.RunMode.RawPower);
   }
   
   public void init() {
      turretAng.set(0.5);
      turretAng2.set(0.5);
      limba.set(0);
   }
   
   public void setSpeed(double dist) {
      // LUT: distanta -> viteza.
      targetVelocity = -0.14039 * dist * dist + 12.86939 * dist + 730.59679;
      
      controller.setTolerance(25);
      if (!controller.atSetPoint()) controller.setPIDF(kP, kI, kD, kF);
      else controller.setPIDF(0, 0, 0, kF);
      
      flywheel.set(controller.calculate(flywheel.getVelocity(), targetVelocity) * 12.0 / battery.getVoltage());
      flywheel2.set(controller.calculate(flywheel.getVelocity(), targetVelocity) * 12.0 / battery.getVoltage());
   }
   
   public void setAngle(double speed) {
      //  LUT: viteza -> pozitia rampei.
      rampPos = 0.0000583333 * speed * speed - 0.109333 * speed + 51.53;
      
      limba.set(Math.clamp(rampPos, 0, 0.7));
   }
   
   public void turn(double angle) {
      Pose pose = follower.pose();
      
      //convertire din unghi de la robot in unghi de tureta
      angle = AngleUnit.normalizeDegrees(angle - Math.toDegrees(pose.heading()) - 180);
      
      //convertire in pozitie de servo (pos initial + unghi/nr total de grade)
      double turretPos = 0.5 + angle / 240;
      
      turretAng.set(Math.clamp(turretPos, 0, 1));
      turretAng2.set(Math.clamp(turretPos, 0, 1));
   }
   
   public boolean atSpeed() {
      controller.setTolerance(25);
      return controller.atSetPoint();
   }
   
   public double getSpeed() { return targetVelocity; }
   
   public double getVelocity() { return flywheel.getVelocity(); }
   
   public double getAngle() { return limba.get(); }
   
   public void stop() {
      flywheel.set(0);
      flywheel2.set(0);
   }
}
