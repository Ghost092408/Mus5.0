package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test4.distOffset;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test4.rampOffset;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test4.speedOffset;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.hardware.motors.Motor;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

@Configurable
public class TurretSubsystem {
   private final MotorEx flywheel;
   private final MotorEx flywheel2;
   private final ServoEx limba;
   private final VoltageSensor battery;

   public double targetVelocity = 0;
   public double rampPos = 0.105;

   private final PIDFController controller = new PIDFController(kP, kI, kD, kF);

   public TurretSubsystem(HardwareMap hardwareMap) {
      flywheel = new MotorEx(hardwareMap, "turret");
      flywheel2 = new MotorEx(hardwareMap, "turret2");
      limba = new ServoEx(hardwareMap, "rampAng");
      battery = hardwareMap.voltageSensor.iterator().next();

      flywheel.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
      flywheel2.setZeroPowerBehavior(Motor.ZeroPowerBehavior.FLOAT);
      flywheel.setRunMode(Motor.RunMode.RawPower);
      flywheel2.setRunMode(Motor.RunMode.RawPower);
      flywheel.setInverted(true);
      flywheel2.setInverted(true);
   }

   public void setSpeed(double dist) {
      // getDistHive() furnizeaza distanta geometrica, fara distOffset.
      // Aplicam offsetul o singura data, ca in Test4.
      double distantaFolosita = dist + distOffset;
      targetVelocity = 1296.06123 * Math.pow(1.00326, distantaFolosita)
              + speedOffset;

      controller.setTolerance(25);
      if (!controller.atSetPoint()) {
         controller.setPIDF(kP, kI, kD, kF);
      } else {
         controller.setPIDF(0, 0, 0, kF);
      }

      // O singura evaluare PID, aceeasi comanda pentru ambele motoare.
      double power = controller.calculate(flywheel.getVelocity(), targetVelocity)
              * 12.0 / battery.getVoltage();
      flywheel.set(power);
      flywheel2.set(power);
   }

   public void setAngle(double speed) {
      // speed este viteza ceruta, inclusiv speedOffset, ca in Test4.
      rampPos = 0.000978596 * speed - 1.28736 + rampOffset;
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
      controller.reset();
   }
}
