package org.firstinspires.ftc.teamcode.teleOps.debug;

import static org.firstinspires.ftc.teamcode.pedro.Drawing.ROBOT_RADIUS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.flower;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.idleInt;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.headingTolerance;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.lopataPos;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.rest;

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
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Drawing;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import java.util.List;

@TeleOp(name = "Test1Robot - curent", group = "Debug")
@Configurable
public class Testrobot1 extends LinearOpMode {
    public static double turretSpeed = 0;
    public static double rampPos = 0.105;

    //offset pentru inclinatie teren
    public static double offsetX = 0;

    // Mod de test: L3. Puterile sunt comenzi PWM, NU amperi ceruti.
    // In modul normal se pastreaza comenzile din TestRobot.
    public static double putereIntakeTest = 0;
    public static double putereTransferTest = 0;
    public static double putereIntakeReverse = -0.20;
    public static double putereTransferReverse = 0;

    // Eticheta introdusa de tine, nu o masuratoare automata.
    public static int bileRealeTest = 0;
    public static double prag3A = 2.2, prag2A = 1.8, prag1A = 0.8;
    public static long ignorarePornireMs = 100, timeoutTotalMs = 3000;
    private int tinta = -1, subPrag;
    private long pornit;
    private boolean terminat;
    private static final long MASURARE_MS = 50;
    private static final long ALTE_MOTOARE_MS = 250;

    private final MotorMeter[] ampermetre = new MotorMeter[8];
    private boolean modTest;
    private long ultimaMasurare = -1000, ultimaMasurareAltele = -1000;
    private final ElapsedTime ceasTest = new ElapsedTime();
    private double voltajMinim = Double.POSITIVE_INFINITY;
    private String mesajTest = "L3: porneste modul de test";
    private int etichetaAnterioara = 0;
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

        ampermetre[0] = new MotorMeter("intake", intake);
        ampermetre[1] = new MotorMeter("transfer", transfer);
        ampermetre[2] = new MotorMeter("turret", turret);
        ampermetre[3] = new MotorMeter("turret2", turret2);
        ampermetre[4] = new MotorMeter("stangaFata", frontLeft);
        ampermetre[5] = new MotorMeter("dreaptaFata", frontRight);
        ampermetre[6] = new MotorMeter("stangaSpate", backLeft);
        ampermetre[7] = new MotorMeter("dreaptaSpate", backRight);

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
        boolean autoState = true;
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

        telemetry.addLine("Test1Robot: comenzile tale normale + ampermetre.");
        telemetry.addLine("L3: test; X tinut: reverse; tine sus/dreapta/jos/stanga: 3/2/1/golire.");
        telemetry.addLine("R3: reseteaza mediile si maximele. Configurari in Panels/Test1Robot.");
        telemetry.update();
        ceasTest.reset();
        try {
            waitForStart();

            //resetare pozitie din auto pentru urmatorul meci
            if (opModeIsActive())
                PoseStorage.pose = null;

            while(opModeIsActive() && !isStopRequested()) {
                for(LynxModule hub : allHubs) {
                    hub.clearBulkCache();
                }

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

                // L3 schimba modul. La schimbare oprim comenzile ramase active.
                if (currentGamepad1.left_stick_button && !previousGamepad1.left_stick_button) {
                    modTest = !modTest;
                    opresteEvacuarea("Mod " + (modTest ? "TEST" : "NORMAL"));
                    if (turnCommand != null) {
                        turnCommand.cancel();
                        turnCommand = null;
                    }
                    follower.stop();
                    intake.setPower(0);
                    transfer.setPower(0);
                    turret.setPower(0);
                    turret2.setPower(0);
                    controller.reset();
                    drivingState = true;
                    lookState = false;
                    intakeState = false;
                    intakeRState = false;
                    transferState = false;
                    turretState = false;
                    turretAtTarget = false;
                    resetMasuratori();
                }
                if (currentGamepad1.right_stick_button && !previousGamepad1.right_stick_button) {
                    resetMasuratori();
                }
                if (bileRealeTest != etichetaAnterioara) {
                    etichetaAnterioara = bileRealeTest;
                    resetMasuratori();
                }

                long acumMs = (long) ceasTest.milliseconds();
                boolean citireNoua = false;
                if (acumMs - ultimaMasurare >= MASURARE_MS) {
                    ampermetre[0].sample();
                    ampermetre[1].sample();
                    ultimaMasurare = acumMs;
                    citireNoua = true;
                }
                if (acumMs - ultimaMasurareAltele >= ALTE_MOTOARE_MS) {
                    for (int i = 2; i < ampermetre.length; i++) ampermetre[i].sample();
                    ultimaMasurareAltele = acumMs;
                }
                double voltaj = battery.getVoltage();
                if (Double.isFinite(voltaj) && voltaj > 0) {
                    voltajMinim = Math.min(voltajMinim, voltaj);
                }

                //sistem de miscare
                if (previousGamepad1.touchpad && !currentGamepad1.touchpad)
                    drivingState = !drivingState;

                if (drivingState && !lookState)
                    follower.manual(
                            -gamepad1.left_stick_y,
                            -gamepad1.left_stick_x,
                            -gamepad1.right_stick_x
                    );

                if (!modTest) {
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

                }

                //distanta pana la hive
                if(pose.y() < 72)
                    dist = Math.hypot(hive1xC - pose.x(), hive1yC - pose.y() - offsetX);
                else
                    dist = Math.hypot(hive2xC - pose.x(), hive2yC - pose.y() + offsetX);

                if (!modTest) {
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
                    if(!autoState && (previousGamepad1.y && !currentGamepad1.y))
                        transferState = !transferState;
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

                    //auto & manual fire
                    if(previousGamepad1.left_bumper && !currentGamepad1.left_bumper)
                        autoState = !autoState;
                    if(autoState) {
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

                            if(turretAtTarget && turnCommand != null && turnCommand.isFinished())
                                transferState = true;
                        }else {
                            drivingState = true;
                            lookState = false;
                            turretState = false;
                            transferState = false;
                        }
                    }else {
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

                        if(currentGamepad1.touchpad && !previousGamepad1.touchpad)
                            lookState = !lookState;
                    }

                    //tureta
                    if(turretState) {
                        // LUT: distanta -> viteza.
                        turretSpeed = 1296.06123 * Math.pow(1.00326, dist);

                        //  LUT: viteza -> pozitia rampei.
                        rampPos = 0.000978596 * turretSpeed - 1.28736;

                        if(!controller.atSetPoint()) controller.setPIDF(kP, kI, kD, kF);
                        else controller.setPIDF(0, 0, 0, kF);
                        double power = controller.calculate(turret.getVelocity(), turretSpeed)
                                * 12.0 / battery.getVoltage();
                        turret.setPower(power);
                        turret2.setPower(power);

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
                        if(pose.y() < 72) {
                            angle = Math.toDegrees(Math.atan2(hive1yC - pose.y() - offsetX, hive1xC - pose.x()));
                            Drawing.drawPoint(hive1xC, hive1yC);
                        } else {
                            angle = Math.toDegrees(Math.atan2(hive2yC - pose.y() + offsetX, hive2xC - pose.x()));
                            Drawing.drawPoint(hive2xC, hive2yC);
                        }

                        angle = angle > 180 ? angle - 180 : 360 - (180 - angle);

                        if(turnCommand == null) {
                            turnCommand = new TurnToCommand(follower, angle, AngleUnit.DEGREES)
                                    .setHeadingTolerance(headingTolerance, AngleUnit.DEGREES);
                            CommandScheduler.getInstance().schedule(turnCommand);
                        }
                    } else if(turnCommand != null) {
                        turnCommand.cancel();
                        turnCommand = null;
                        follower.stop();
                    }

                } else {
                    // In test nu pornim flywheel-urile si nu orientam robotul spre hive.
                    turret.setPower(0);
                    turret2.setPower(0);
                    lookState = false;
                    lopata.setPosition(lopataState ? flower : rest);
                    rampaAng.setPosition(Math.clamp(rampPos, 0.105, 0.5));
                    controlTest(currentGamepad1, previousGamepad1, intake, transfer,
                            acumMs, citireNoua);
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
                afiseazaCurent(panelsTelemetry, voltaj);
                panelsTelemetry.update(telemetry);
                idle();
            }
        } finally {
            if (turnCommand != null) turnCommand.cancel();
            CommandScheduler.getInstance().reset();
            follower.stop();
            for (MotorMeter m : ampermetre) m.motor.setPower(0);
            for (LynxModule hub : allHubs)
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
    }
    private void controlTest(Gamepad curent, Gamepad anterior,
                             DcMotorEx intake, DcMotorEx transfer,
                             long acum, boolean citireNoua) {
        int cerut = curent.dpad_left ? 0 : curent.dpad_up ? 3 :
                curent.dpad_right ? 2 : curent.dpad_down ? 1 : -1;
        if (cerut >= 0) {
            transfer.setPower(0);
            if (cerut != tinta) {
                tinta = cerut;
                pornit = acum;
                terminat = false;
                subPrag = 0;
                putereIntakeTest = putereTransferTest = 0;
                mesajTest = tinta == 0 ? "Golire manuala maxima" : "Evacuare spre tinta " + tinta;
            }
            if (tinta > 0 && !terminat) {
                double prag = tinta == 3 ? prag3A : tinta == 2 ? prag2A : prag1A;
                if (!(prag > 0 && Double.isFinite(prag)) || acum - pornit >= timeoutTotalMs) {
                    terminat = true;
                    mesajTest = "STOP: timeout sau prag invalid";
                } else if (citireNoua && acum > pornit && acum - pornit >= ignorarePornireMs) {
                    double a = ampermetre[0].raw;
                    if (!Double.isFinite(a) || a <= 0) {
                        terminat = true;
                        mesajTest = "STOP: curent nul sau invalid";
                    } else {
                        subPrag = a <= prag ? subPrag + 1 : 0;
                        if (subPrag >= 2) {
                            terminat = true;
                            mesajTest = "Prag atins. Verifica fizic bilele.";
                        }
                    }
                }
            }
            intake.setPower(terminat ? 0 : tinta == 0 ? -1 : reverse(putereIntakeReverse));
            return;
        }
        if (tinta >= 0 || (anterior.x && !curent.x)) opresteEvacuarea("Oprit la eliberare");
        intake.setPower(curent.x ? reverse(putereIntakeReverse) : power(putereIntakeTest));
        transfer.setPower(curent.x ? reverse(putereTransferReverse) : power(putereTransferTest));
    }

    private void opresteEvacuarea(String mesaj) {
        tinta = -1;
        terminat = false;
        putereIntakeTest = putereTransferTest = 0;
        mesajTest = mesaj;
    }

    private static double power(double valoare) {
        return Double.isFinite(valoare) ? Range.clip(valoare, -1, 1) : 0;
    }

    private static double reverse(double valoare) {
        return -Math.abs(power(valoare));
    }

    private void resetMasuratori() {
        for (MotorMeter m : ampermetre) m.reset();
        voltajMinim = Double.POSITIVE_INFINITY;
        ultimaMasurare = ultimaMasurareAltele = -1000;
    }

    private void afiseazaCurent(TelemetryManager t, double voltaj) {
        t.addData("Mod", modTest ? "TEST CURENT (L3 iesire)" : "NORMAL (L3 test)");
        t.addData("Baterie V", voltaj);
        t.addData("Baterie minim V", Double.isFinite(voltajMinim) ? voltajMinim : "n/a");
        for (MotorMeter m : ampermetre) {
            t.addData(m.name + " A brut / mediu / max", String.format(java.util.Locale.US,
                    "%.3f / %.3f / %.3f", m.raw, m.mean(), m.max));
            t.addData(m.name + " putere / ticks/s", String.format(java.util.Locale.US,
                    "%.2f / %.1f", m.motor.getPower(), m.motor.getVelocity()));
        }
        t.addData("Eticheta bile reale (manual)", bileRealeTest);
        t.addData("Intake abatere standard A", ampermetre[0].std());
        t.addData("Transfer abatere standard A", ampermetre[1].std());
        t.addData("Probe intake / transfer", ampermetre[0].samples + " / " + ampermetre[1].samples);
        t.addData("Evacuare", mesajTest);
        t.addData("Tinta selectata", tinta);
        t.addData("Praguri 3 / 2 / 1 (A)", prag3A + " / " + prag2A + " / " + prag1A);
        t.addData("TEST", "Tine sus=3, dreapta=2, jos=1, stanga=golire maxima");

    }

    private static class MotorMeter {
        final String name;
        final DcMotorEx motor;
        double raw = Double.NaN, average = 0, m2 = 0, max = Double.NaN;
        long samples;

        MotorMeter(String name, DcMotorEx motor) {
            this.name = name;
            this.motor = motor;
        }

        void sample() {
            raw = motor.getCurrent(CurrentUnit.AMPS);
            if (!Double.isFinite(raw) || raw < 0) {
                raw = Double.NaN;
                return;
            }
            samples++;
            double delta = raw - average;
            average += delta / samples;
            m2 += delta * (raw - average);
            max = Double.isFinite(max) ? Math.max(max, raw) : raw;
        }

        double mean() { return samples == 0 ? Double.NaN : average; }
        double std() { return samples < 2 ? Double.NaN : Math.sqrt(Math.max(0, m2 / (samples - 1))); }

        void reset() {
            raw = max = Double.NaN;
            average = m2 = 0;
            samples = 0;
        }
    }

}
