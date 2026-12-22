package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import java.util.List;
import com.seattlesolvers.solverslib.command.SubsystemBase;

public class CameraSubsystem extends SubsystemBase {
   private final Limelight3A camera;
   //private final Servo servoCamera;

   boolean vedebile = false;
   double directie = 0;
   int nrbile = 0;
   int bilerobot = 0;
   boolean plin = false;
   int hive1 = 0;
   int hive2 = 0;
   int hive3 = 0;
   int hive4 = 0;
   boolean hivejos = false;

   public CameraSubsystem(HardwareMap hardwareMap) {
      camera = hardwareMap.get(Limelight3A.class, "LimeLight");
      //servoCamera = hardwareMap.get(Servo.class, "servo camera");
   }

   public void pipeline(int x) {
      // 0 este pentru cele albastre 1 pentru cele rosii 2 este pentru apriltaguri
      camera.pipelineSwitch(x);
   }

   public void porneste() {
      camera.start();
   }

   public void update() {
      vedebile = false;
      directie = 0;
      nrbile = 0;
      bilerobot = 0;
      plin = false;
      hive1 = 0;
      hive2 = 0;
      hive3 = 0;
      hive4 = 0;
      hivejos = false;

      LLResult rezultat = camera.getLatestResult();
      if (rezultat == null) {
         return;
      }

      double[] date = rezultat.getPythonOutput();

      vedebile = date[0] == 1;
      directie = date[1];
      nrbile = (int) date[2];
      bilerobot = (int) date[8];
      plin = date[9] > 0.5;
      hive1 = (int) date[20];
      hive2 = (int) date[22];
      hive3 = (int) date[24];
      hive4 = (int) date[26];
      /*if ( hive1 !=0 || hive2!=0 || hive3!=0 || hive4!=0 )
      {
         boolean hivejos = true;
      }*/


      if (date == null || date.length < 30) {
         return;
      }
   }

   public void start() {
      camera.start();
   }

   public boolean VedeBile() {
      return vedebile;
   }

   public double Directie() {
      return directie;
   }

   public boolean VedeAprilTag(int idCautat) {
      LLResult rezultat = camera.getLatestResult();

      if (rezultat == null) {
         return false;
      }

      // Verificăm că rezultatul provine din pipeline-ul pentru AprilTaguri.
      if (rezultat.getPipelineIndex() != 2 || !rezultat.isValid()) {
         return false;
      }

      List<LLResultTypes.FiducialResult> taguri =
              rezultat.getFiducialResults();

      if (taguri == null) {
         return false;
      }

      for (LLResultTypes.FiducialResult tag : taguri) {
         if (tag.getFiducialId() == idCautat) {
            return true;
         }
      }

      return false;
   }

   //    public void setPozitieCamera(double pozitie) {
//        servoCamera.setPosition(pozitie);
//    }
   public int NrBile() {
      return nrbile;
   }

   public int BileRobot() {
      return bilerobot;
   }

   public LLResult getRezultat() {
      return camera.getLatestResult();
   }

   public void mergilabile()
   {

   }
}