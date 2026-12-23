package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Arrays;
import java.util.List;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;

public class CameraSubsystem extends SubsystemBase implements AutoCloseable {
   // Limita in coordonatele Pedro. Partea permisa se fixeaza la pornirea AUTO.
   public static final double MIJLOC_IN = 70.75;
   public static final double REZERVA_CM = 10.0;  // peste raza bilei
   public static final boolean ROSU_LA_X_MARE = true;
   public static final int PIPELINE_BILE = 0;

   // Pozitia orizontala a lentilei in pozitia de colectare, fata de centrul Pedro.
   public static final double INAINTE_CM = 0.0;
   public static final double STANGA_CM = 0.0;

   private final Limelight3A camera;
   private final GoBildaPinpointDriver pinpoint;
   private final double[] intrari = new double[18];
   private boolean auto, xMare, pornit, vede, valid;
   private volatile boolean inchis;
   private int pipeline = PIPELINE_BILE, grup, total, inventar;
   private double directie;
   private long expira;
   private String stare = "INIT";

   public CameraSubsystem(HardwareMap hardwareMap) {
      camera = hardwareMap.tryGet(Limelight3A.class, "LimeLight");
      pinpoint = hardwareMap.tryGet(GoBildaPinpointDriver.class, "pinpoint");
      intrari[4] = 3;  // bile si HIVE
   }

   public void pornesteAuto(Pose start) {
      if (start == null || !Double.isFinite(start.x()) || Math.abs(start.x() - MIJLOC_IN) < 0.001)
         throw new IllegalArgumentException("Startul trebuie sa fie pe una dintre jumatati");
      auto = true;
      xMare = start.x() > MIJLOC_IN;
      intrari[3] = (xMare == ROSU_LA_X_MARE) ? 2 : 1;
      intrari[9] = xMare ? 1 : -1;
      intrari[11] = intrari[9] * MIJLOC_IN * 0.0254;
      intrari[12] = INAINTE_CM / 100;
      intrari[13] = STANGA_CM / 100;
      intrari[15] = REZERVA_CM / 100;
      alegcebilevreau(PIPELINE_BILE);
      start();
   }

   // Apeleaza imediat dupa o actualizare NOUA Pedro, cu camera stabila in pozitia bile.
   // Cand camera e ridicata spre HIVE sau se misca, foloseste updateAuto(null).
   public void updateAuto(Pose pose) { updateAuto(pose, System.nanoTime()); }

   public void updateAuto(Pose pose, long timpNs) {
      invalideaza();
      if (!pornit || !auto || inchis) return;
      long age = System.nanoTime() - timpNs;
      if (pose == null || pinpoint == null || age < 0 || age > MAX_NS ||
              pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY ||
              !Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(pose.heading())) {
         trimite(700, System.nanoTime());
         stare = "Bile blocate";
         return;
      }
      intrari[6] = pose.x() * 0.0254;
      intrari[7] = pose.y() * 0.0254;
      intrari[8] = pose.heading();   // radiani
      trimite(701, timpNs);
      update();
   }

   public void pornesteTeleOp() {
      auto = false;
      intrari[3] = 0;
      alegcebilevreau(PIPELINE_BILE);
      start();
   }

   public void start() {
      if (camera == null) { stare = "Lipseste LimeLight"; return; }
      if (inchis) throw new IllegalStateException("Camera inchisa");
      if (!pornit) {
         camera.start();
         pornit = true;
         worker.scheduleWithFixedDelay(this::expediaza, 0, 30, TimeUnit.MILLISECONDS);
      }
   }

   public void porneste() { start(); }
   public void alegcebilevreau(int x) {
      pipeline = x;
      if (camera != null) camera.pipelineSwitch(x);
   }

   public void setIntake(boolean activ) { intrari[2] = activ ? 1 : 2; }
   public void setTotalScoase(int totalScoase) { intrari[1] = Math.max(0, totalScoase); }
   public void setReset(boolean activ) { intrari[0] = activ ? 1 : 0; }
   public void setMod(int mod, int hive) { intrari[4] = mod; intrari[5] = hive; }

   // Expedierea HTTP se face in fundal. Pastram doar ultima pozitie.
   private static final long MAX_NS = 180_000_000L;
   private final ScheduledExecutorService worker = Executors.newSingleThreadScheduledExecutor();
   private static final class Pachet {
      final double[] date;
      final long timp;
      Pachet(double[] date, long timp) { this.date = date; this.timp = timp; }
   }
   private final AtomicReference<Pachet> pending = new AtomicReference<>();
   private final long[] timpi = new long[64];
   private final int[] ids = new int[64];
   private int seq = 1 + (int)(Math.random() * 15000000);
   private long ultimul = Long.MIN_VALUE;
   private volatile boolean trimis;

   private void trimite(int mod, long acum) {
      if (intrari[17] != mod) {
         Arrays.fill(ids, 0);
         ultimul = Long.MIN_VALUE;
         intrari[17] = mod;
      }
      if (ultimul != Long.MIN_VALUE && acum - ultimul < 4_000_000L) return;
      ultimul = acum;
      if (++seq > 16000000) seq = 1;
      ids[seq % 64] = seq;
      timpi[seq % 64] = acum;
      intrari[16] = seq;
      pending.set(new Pachet(intrari.clone(), acum));
   }

   private void expediaza() {
      Pachet a = pending.getAndSet(null);
      if (inchis || a == null) return;
      try {
         trimis = System.nanoTime() - a.timp <= MAX_NS && camera.updatePythonInputs(a.date);
      } catch (RuntimeException e) {
         trimis = false;
      }
   }

   private void invalideaza() {
      valid = vede = false;
      directie = 0;
      grup = total = 0;
   }

   public void update() {
      invalideaza();
      if (!pornit || inchis) return;
      if (!auto) trimite(702, System.nanoTime());
      stare = "Astept date noi";
      LLResult r = camera.getLatestResult();
      if (!trimis || r == null || r.getStaleness() > 180 ||
              r.getPipelineIndex() != pipeline || pipeline == 2) return;
      double[] d = r.getPythonOutput();
      if (d == null || d.length < 32 || d[7] != 5 || d[31] != (auto ? 1 : 2)) return;
      int id = (int)d[30];
      if (id <= 0 || id != d[30] || ids[id % 64] != id) return;
      expira = timpi[id % 64] + MAX_NS;
      if (System.nanoTime() - expira >= 0 || !Double.isFinite(d[1]) || Math.abs(d[1]) > 1) return;
      valid = true;
      vede = r.isValid() && d[0] == 1;
      directie = vede ? d[1] : 0;
      grup = vede ? (int)d[2] : 0;
      total = (int)d[3];
      inventar = (int)d[8];
      stare = vede ? "Tinta" : "Fara tinta";
   }

   public boolean DateValide() { return valid && System.nanoTime() - expira < 0; }
   public boolean VedeBile() { return DateValide() && vede; }
   public double Directie() { return VedeBile() ? directie : 0; }
   public int NrBile() { return VedeBile() ? grup : 0; }
   public int TotalBile() { return DateValide() ? total : 0; }
   public int BileRobot() { return inventar; }
   public LLResult getRezultat() { return camera == null ? null : camera.getLatestResult(); }

   public boolean VedeAprilTag(int idCautat) {
      LLResult r = getRezultat();
      if (r == null || r.getStaleness() > 180 || r.getPipelineIndex() != 2 || !r.isValid()) return false;
      List<LLResultTypes.FiducialResult> tags = r.getFiducialResults();
      if (tags != null) for (LLResultTypes.FiducialResult t : tags)
         if (t.getFiducialId() == idCautat) return true;
      return false;
   }

   public void afiseaza(Telemetry t) {
      t.addData("LL stare", stare);
      t.addData("LL zona", auto ? (xMare ? "X > " : "X < ") + MIJLOC_IN : "TeleOp");
      t.addData("LL total / grup", "%d / %d", TotalBile(), NrBile());
      t.addData("LL directie", Directie());
   }

   @Override public void close() {
      inchis = true;
      pending.set(null);
      worker.shutdownNow();
      CommandScheduler.getInstance().unregisterSubsystem(this);
      if (camera != null) camera.stop();
      invalideaza();
   }
}
