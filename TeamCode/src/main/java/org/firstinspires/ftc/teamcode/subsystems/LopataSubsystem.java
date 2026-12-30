package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.flower;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.rest;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.hardware.HardwareDevice;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class LopataSubsystem {
   private final ServoEx lopata;
   
   public LopataSubsystem (HardwareMap hardwareMap){
      lopata = new ServoEx(hardwareMap, "lopata");
   }
   
   public void lower() { lopata.set(flower); }
   
   public void raise() { lopata.set(rest); }
}
