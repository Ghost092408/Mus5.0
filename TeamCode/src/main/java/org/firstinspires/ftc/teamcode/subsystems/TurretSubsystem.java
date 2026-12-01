package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

@Configurable
public class TurretSubsystem {
   private final MotorEx flywheel;
   private final MotorEx flywheel2;
   
   private final ServoEx limba;
   
   VoltageSensor battery;
   
   public double targetVelocity = 0;
   public double rampPos = 0.105;
   
   //schimbat valori din test
   PIDFController controller = new PIDFController(kP, kI, kD, kF);
   
   public TurretSubsystem(HardwareMap hardwareMap) {
      flywheel = new MotorEx(hardwareMap, "turret");
      flywheel2 = new MotorEx(hardwareMap, "turret2");
      
      limba = new ServoEx(hardwareMap, "rampAng");
      
      battery = hardwareMap.voltageSensor.iterator().next();
      
      flywheel.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
      
      flywheel.setRunMode(Motor.RunMode.RawPower);
      
      flywheel.setInverted(true);
      flywheel2.setInverted(true);
   }
   
   public void setSpeed(double dist) {
      double
         dist2 = dist * dist,
         dist3 = dist2 * dist,
         dist4 = dist3 * dist;
      
      targetVelocity = 0.088546 * dist2 - 6.20472 * dist + 1551.63818;
      
      controller.setTolerance(25);
      if (!controller.atSetPoint()) controller.setPIDF(kP, kI, kD, kF);
      else controller.setPIDF(0, 0, 0, kF);
      
      flywheel.set(controller.calculate(flywheel.getVelocity(), targetVelocity) * 12.0 / battery.getVoltage());
      flywheel2.set(controller.calculate(flywheel.getVelocity(), targetVelocity) * 12.0 / battery.getVoltage());
   }
   
   public void setAngle(double speed) {
      double
         ts2 = speed * speed,
         ts3 = ts2 * speed,
         ts4 = ts3 * speed;
      
      rampPos = -3.111878e-11 * ts4 + 1.374979e-7 * ts3 - 0.0002004935 * ts2 + 0.09657078 * speed;
      
      limba.set(Math.clamp(rampPos, 0.105, 0.5));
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
