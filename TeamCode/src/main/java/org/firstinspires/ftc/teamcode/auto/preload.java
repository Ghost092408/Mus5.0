package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.commands.GetFlower;
import org.firstinspires.ftc.teamcode.commands.Launch;
import org.firstinspires.ftc.teamcode.commands.Suck;
import org.firstinspires.ftc.teamcode.subsystems.CameraSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalisationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LopataSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

import java.util.List;

@Autonomous(name = "preload", group = "Autonomous")
@Configurable
public class preload extends LinearOpMode {
    // In CameraSubsystem adauga acest getter, daca nu exista deja:
    // public LLResult getRezultat() { return camera.getLatestResult(); }
    // In update() pastreaza verificarea null/lungime inainte de date[8].
    // Vizibilitatea poate estima tilt-ul numai daca imaginea este orientata
    // spre tagurile hive-ului, fara alte taguri de fundal in zona observata.

    // Numar de cadre DIFERITE consecutive; nu numar de iteratii ale buclei.
    public static int CADRE_CONFIRM_TAG_VIZIBIL = 5;
    public static int CADRE_CONFIRM_TAG_DISPARUT = 8;

    // Prag pentru vechimea datelor, nu o pauza sau o durata de tragere.
    public static long MAX_VECHIME_CAMERA_MS = 250;

    // Verificarea dureaza cel putin 2 secunde, dupa path2().
    public static long CAMERA_CONFIRM_MS = 2000;

    // 270 a fost orientarea fizica confirmata anterior.
    // Daca ai schimbat amplasarea initiala la 90, modifica aceasta valoare.
    public static double START_HEADING_DEGREES = 270;

    // Timp pentru coborarea lopatei, inaintea deplasarii de colectare.
    public static long PAUZA_DUPA_COBORARE_MS = 500;

    // Oprire la floare, cu intake-ul pornit, inaintea revenirii la tragere.
    public static long PAUZA_LA_FLOARE_MS = 2000;

    private static final long LAUNCH_TIME_MS = 3000;

    private Follower follower;
    private TurretSubsystem turret;
    private IntakeSubsystem intake;
    private LocalisationSubsystem localisation;
    private CameraSubsystem vedere;
    private LopataSubsystem lopata;
    private final ElapsedTime timerVerificareCamera = new ElapsedTime();

    private boolean hiveCazut = false;
    private boolean hiveConfirmat = false;
    private boolean verificareActiva = false;
    private int cadreCuTag = 0;
    private int cadreFaraTag = 0;
    private double ultimaMarcaCadru = Double.NaN;
    private String observatieCamera = "Inca neverificata";

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private Pose start;

    // Punctele comune. path2 ramane punctul de verificare a camerei.
    private final Pose launchStart = poseFactory.of(90.1906, 117.7339, 87);
    private final Pose launchStartSegment1Heading = poseFactory.of(90.1906, 117.7339, 270);
    private final Pose launchStartSegment2Start = poseFactory.of(90.1906, 117.7339, -90);
    private final Pose launchStartSegment2End = poseFactory.of(90.1906, 117.7339, 87);
    private final Pose point2Start = poseFactory.of(90.1906, 117.7339, 87);
    private final Pose point2 = poseFactory.of(83.4687, 102.1167, 90);
    // Dupa observarea de la point2, ambele cazuri pleaca de aici spre garden.
    private final Pose turnGardenStart = poseFactory.of(83.4687, 102.1167, 0);
    private final Pose turnGarden = poseFactory.of(107.2533, 130.501, 0);
    private final Pose collectGardenStart = poseFactory.of(107.2533, 130.501, 0);
    private final Pose collectGarden = poseFactory.of(128.5486, 130.2756, 0);

    // Cu tilt.
    private final Pose launchGardenStart = poseFactory.of(128.5486, 130.2756, 0);
    private final Pose launchGarden = poseFactory.of(92.2451, 19.228, 283);
    private final Pose launchGardenControl1 = poseFactory.of(111.4329, 112.234, 0);
    private final Pose launchGardenControl2 = poseFactory.of(133.4129, 41.493, 0);
    private final Pose joslopataStart = poseFactory.of(92.2451, 19.228, 283);
    private final Pose joslopata = poseFactory.of(94.5191, 28.1583, 270);
    private final Pose point6 = poseFactory.of(94.8066, 11.7042, 270);
    private final Pose point7Start = poseFactory.of(94.8066, 11.7042, 270);
    private final Pose point7 = poseFactory.of(92.8712, 19.0548, 300);
    private final Pose parkStart = poseFactory.of(92.8712, 19.0548, 270);
    private final Pose park = poseFactory.of(125.6665, 22.6768, 240);

    // Fara tilt.
    private final Pose point5Start = poseFactory.of(128.5486, 130.2756, 0);
    private final Pose point5 = poseFactory.of(88.5509, 117.7058, 85);
    private final Pose joslopata1Start = poseFactory.of(88.5509, 117.7058, 0);
    private final Pose joslopata1 = poseFactory.of(94.706, 26.2751, 270);
    private final Pose joslopata1Control1 = poseFactory.of(127.9878, 117.1557, 0);
    private final Pose joslopata1Control2 = poseFactory.of(133.4129, 41.493, 0);
    private final Pose point7FaraTilt = poseFactory.of(94.8066, 12.0398, 270);
    private final Pose point8Start = poseFactory.of(94.8066, 12.0398, 270);
    private final Pose point8 = poseFactory.of(92.8712, 19.0548, 300);
    private final Pose launchGardenStartFaraTilt = poseFactory.of(92.8712, 19.0548, 270);
    private final Pose launchGardenFaraTilt = poseFactory.of(127.99, 24.8021, 240);

    public Command autoRoutine() {
        return sequential(
                follow(follower, launchStart()),
                timedLaunch(),
                follow(follower, path2()),

                // Robotul ramane la point2 cat timp verificam camera.
                verificaHive(),

                follow(follower, turnGarden()),
                deadline(
                        follow(follower, collectGarden()),
                        ivy(new Suck(intake))
                ),

                conditional(
                        () -> hiveCazut,
                        autoCuTilt(),
                        autoFaraTilt()
                )
        );
    }

    public Command autoCuTilt() {
        return sequential(
                follow(follower, launchGarden()),
                timedLaunch(),

                // Ajunge la joslopata cu lopata ridicata.
                follow(follower, joslopata()),
                instant(lopata::lower),

                // Abia de aici GetFlower coboara lopata si o tine jos.
                deadline(
                        sequential(
                                waitMs(PAUZA_DUPA_COBORARE_MS),
                                deadline(
                                        sequential(
                                                follow(follower, path6()),
                                                waitMs(PAUZA_LA_FLOARE_MS),
                                                follow(follower, path7())
                                        ),
                                        ivy(new Suck(intake))
                                ),
                                // Intake-ul de colectare s-a oprit.
                                // Launch alimenteaza tragerea; lopata ramane jos.
                                instant(intake::stop),
                                timedLaunch()
                        ),
                        ivy(new GetFlower(lopata))
                ),

                // GetFlower.end() ridica lopata dupa tragere.
                follow(follower, park())
        );
    }

    public Command autoFaraTilt() {
        return sequential(
                follow(follower, path5()),
                timedLaunch(),

                // Curba inlocuieste fostul launchGarden din acest caz.
                // La sosire NU tragem; mai intai colectam floarea.
                follow(follower, joslopata1()),
                instant(lopata::lower),

                // Coboara numai dupa sosirea la joslopata1.
                deadline(
                        sequential(
                                waitMs(PAUZA_DUPA_COBORARE_MS),
                                deadline(
                                        sequential(
                                                follow(follower, path7FaraTilt()),
                                                waitMs(PAUZA_LA_FLOARE_MS),
                                                follow(follower, path8())
                                        ),
                                        ivy(new Suck(intake))
                                ),
                                // Lopata ramane jos inclusiv in timpul tragerii.
                                instant(intake::stop),
                                timedLaunch()
                        ),
                        ivy(new GetFlower(lopata))
                ),

                // Lopata este acum ridicata; executa ultimul traseu exportat.
                follow(follower, launchGardenFaraTilt())
        );
    }

    private void incepeObservatia() {
        cadreCuTag = 0;
        cadreFaraTag = 0;
        verificareActiva = true;

        // Ignoram rezultatul deja disponibil; asteptam cadre capturate ulterior.
        LLResult rezultat = vedere.getRezultat();
        ultimaMarcaCadru = rezultat == null
                ? Double.NaN : rezultat.getTimestamp();
    }

    // -1 = nu avem un cadru nou utilizabil; 0 = fara tag; 1 = tag vizibil.
    private int citesteCadruAprilTagNou() {
        LLResult rezultat = vedere.getRezultat();
        if (rezultat == null
                || rezultat.getPipelineIndex() != 2
                || rezultat.getStaleness() > Math.max(1L, MAX_VECHIME_CAMERA_MS)) {
            cadreCuTag = 0;
            cadreFaraTag = 0;
            observatieCamera = "Fara date recente din pipeline-ul 2";
            return -1;
        }

        double marca = rezultat.getTimestamp();
        if (!Double.isFinite(marca)) {
            cadreCuTag = 0;
            cadreFaraTag = 0;
            observatieCamera = "Timestamp camera invalid";
            return -1;
        }

        // Polling-ul poate livra acelasi rezultat de mai multe ori.
        if (Double.compare(marca, ultimaMarcaCadru) == 0) return -1;

        if (Double.isFinite(ultimaMarcaCadru) && marca < ultimaMarcaCadru) {
            // O repornire a camerei intrerupe seria de cadre.
            cadreCuTag = 0;
            cadreFaraTag = 0;
            ultimaMarcaCadru = marca;
            observatieCamera = "Camera repornita; reincep seria de cadre";
            return -1;
        }
        ultimaMarcaCadru = marca;

        List<LLResultTypes.FiducialResult> taguri = rezultat.getFiducialResults();

        // Un rezultat nou fara tinta este o observatie utilizabila.
        // isValid() indica o tinta detectata, nu sanatatea conexiunii USB.
        if (rezultat.isValid() && taguri == null) {
            cadreCuTag = 0;
            cadreFaraTag = 0;
            observatieCamera = "Rezultat fara lista AprilTag";
            return -1;
        }

        boolean vedeTag = rezultat.isValid() && taguri != null && !taguri.isEmpty();
        observatieCamera = vedeTag ? "AprilTag vizibil" : "Cadru nou fara AprilTag";
        return vedeTag ? 1 : 0;
    }

    public Command verificaHive() {
        return Command.build()
                .setStart(() -> {
                    hiveConfirmat = false;
                    incepeObservatia();
                    timerVerificareCamera.reset();
                    observatieCamera = "Verific la point2, timp de 2 secunde";
                })
                .setExecute(() -> {
                    if (hiveConfirmat) return;

                    int observatie = citesteCadruAprilTagNou();
                    if (observatie == -1) return;

                    if (observatie == 1) {
                        cadreCuTag++;
                        cadreFaraTag = 0;
                    } else {
                        cadreFaraTag++;
                        cadreCuTag = 0;
                    }

                    // Nu alegem niciun caz inainte de cele 2000 ms.
                    if (timerVerificareCamera.milliseconds()
                            < Math.max(0L, CAMERA_CONFIRM_MS)) return;

                    if (cadreCuTag >= Math.max(1, CADRE_CONFIRM_TAG_VIZIBIL)) {
                        hiveCazut = false;
                        hiveConfirmat = true;
                    } else if (cadreFaraTag >= Math.max(1, CADRE_CONFIRM_TAG_DISPARUT)) {
                        // Estimare din lipsa tagului, cu camera indreptata spre hive.
                        hiveCazut = true;
                        hiveConfirmat = true;
                    }
                })
                .setDone(() -> hiveConfirmat)
                .setEnd(endCondition -> verificareActiva = false);
    }

    public Command timedLaunch() {
        return deadline(
                waitMs(LAUNCH_TIME_MS),
                ivy(new Launch(turret, intake, localisation))
        );
    }

    private Command ivy(com.seattlesolvers.solverslib.command.Command command) {
        return Command.build()
                .setStart(command::initialize)
                .setExecute(command::execute)
                .setDone(command::isFinished)
                .setEnd(endCondition -> command.end(!command.isFinished()));
    }

    // Metoda pastrata pentru o rotire pe loc, daca vrei sa o adaugi in strategie.
    // Gradele sunt orientari absolute pe teren.
    public Command intoarceLa(double grade) {
        final Pose[] tinta = new Pose[1];
        return Command.build()
                .setStart(() -> {
                    Pose acum = follower.pose();
                    tinta[0] = poseFactory.of(acum.x(), acum.y(), grade);
                    follower.hold(tinta[0]);
                })
                .setDone(() -> {
                    if (tinta[0] == null) return false;
                    double diferenta = tinta[0].heading() - follower.pose().heading();
                    double eroare = Math.atan2(Math.sin(diferenta), Math.cos(diferenta));
                    return Math.abs(eroare) <= Math.toRadians(2);
                });
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        CommandScheduler.getInstance().reset();

        // Folosim un singur Follower, actualizat de periodic() din localisation.
        localisation = new LocalisationSubsystem(hardwareMap);
        follower = localisation.getFollower();
        start = poseFactory.of(86.649, 131.0875, START_HEADING_DEGREES);
        follower.setPose(start);
        follower.update();

        turret = new TurretSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        lopata = new LopataSubsystem(hardwareMap);
        lopata.raise();
        vedere = new CameraSubsystem(hardwareMap);
        vedere.alegcebilevreau(2);
        vedere.start();

        telemetry.addData("Heading initial (grade)", START_HEADING_DEGREES);
        telemetry.addLine("Detectie hive prin vizibilitatea AprilTagurilor, fara ID-uri.");
        telemetry.addLine("Camera trebuie orientata spre tagurile hive-ului.");
        telemetry.addData("Verificare dupa path2 (ms)", CAMERA_CONFIRM_MS);
        telemetry.addData("Cadre pentru tag vizibil", CADRE_CONFIRM_TAG_VIZIBIL);
        telemetry.addData("Cadre pentru tag disparut", CADRE_CONFIRM_TAG_DISPARUT);
        telemetry.update();

        waitForStart();
        if (isStopRequested()) return;
        schedule(autoRoutine());

        while (opModeIsActive()) {
            vedere.update();
            CommandScheduler.getInstance().run();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading (grade)", Math.toDegrees(follower.pose().heading()));
            telemetry.addData("Verific camera", verificareActiva);
            telemetry.addData("Camera", observatieCamera);
            telemetry.addData("Timp verificare camera (ms)", verificareActiva
                    ? timerVerificareCamera.milliseconds() : 0);
            telemetry.addData("Cadre consecutive cu tag", cadreCuTag);
            telemetry.addData("Cadre consecutive fara tag", cadreFaraTag);
            telemetry.addData("Stare hive", !hiveConfirmat ? "Necunoscuta"
                    : (hiveCazut ? "Estimat cazut: traseul original"
                    : "Estimat ridicat: path5 si tragere in plus"));

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            telemetry.update();
            idle();
        }
    }

    public Path launchStart() {
        return Paths.line(start, launchStart).heading(
                Interpolator.piecewise()
                        .until(0.5, Interpolator.constant(launchStartSegment1Heading))
                        .until(1, Interpolator.linear(launchStartSegment2Start, launchStartSegment2End))
        );
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path turnGarden() {
        return Paths.line(turnGardenStart, turnGarden).linear(turnGardenStart, turnGarden);
    }

    public Path collectGarden() {
        return Paths.line(collectGardenStart, collectGarden).linear(collectGardenStart, collectGarden);
    }

    public Path launchGarden() {
        return Paths.curve(launchGardenStart, launchGardenControl1, launchGardenControl2, launchGarden)
                .linear(launchGardenStart, launchGarden);
    }

    public Path joslopata() {
        return Paths.line(joslopataStart, joslopata).linear(joslopataStart, joslopata);
    }

    public Path path6() {
        return Paths.line(joslopata, point6).constant(point6);
    }

    public Path path7() {
        return Paths.line(point7Start, point7).linear(point7Start, point7);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }

    public Path path5() {
        return Paths.line(point5Start, point5).linear(point5Start, point5);
    }

    public Path joslopata1() {
        return Paths.curve(joslopata1Start, joslopata1Control1, joslopata1Control2, joslopata1)
                .linear(joslopata1Start, joslopata1);
    }

    public Path path7FaraTilt() {
        return Paths.line(joslopata1, point7FaraTilt).constant(point7FaraTilt);
    }

    public Path path8() {
        return Paths.line(point8Start, point8).linear(point8Start, point8);
    }

    public Path launchGardenFaraTilt() {
        return Paths.line(launchGardenStartFaraTilt, launchGardenFaraTilt)
                .linear(launchGardenStartFaraTilt, launchGardenFaraTilt);
    }
}

