package org.firstinspires.ftc.teamcode.teleOps.debug;

import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.balls;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.flower;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yS;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.idleInt;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2x;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2y;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.lopataPos;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.rest;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.hardware.limelightvision.LLResult;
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
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.controller.PIDFController;
import com.seattlesolvers.solverslib.util.Timing;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Drawing;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;
import org.firstinspires.ftc.teamcode.subsystems.CameraSubsystem;

import java.util.List;
import java.util.concurrent.TimeUnit;

@TeleOp
@Configurable
public class TestTureta extends LinearOpMode {
    public static double turretSpeed = 0;
    public static double rampPos = 0;
    public static double turretPos = 0;

    //filmati in slow-mo ca sa va dati seama cat dureaza sa intre bilele in cos (sec)
    //daca bilele merg prea in fata atunci creste variabila, invers scade
    public static double flightTime = 0.6;

    public CameraSubsystem vedere;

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

        vedere = new CameraSubsystem(hardwareMap);

        Follower follower;
        Drawing.init();

        //setare pozitie dupa auto
        follower = Constants.create(hardwareMap);
        if (PoseStorage.pose != null)
            follower.setPose(PoseStorage.pose);
        else
            //coltul terenului +- dimenisunile robotului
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
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turret2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        boolean intakeState = false;
        boolean transferState = false;
        boolean intakeRState = false;
        boolean turretState = false;
        boolean turretAtTarget = false;
        boolean lookState = false;
        boolean autoTurretState = true;
        boolean lopataState = false;
        boolean relocState =false;
        double turretRampTime = 0;
        double dist;
        double angle = 0;

        Timing.Timer pipeTimer = new Timing.Timer(500, TimeUnit.MILLISECONDS);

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

        vedere.pornesteTeleOp();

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

            vedere.update();

            //sistem de miscare
            follower.manual(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x
            );

            //tine tureta in fata robotului cand nu e folosita
            if(!lookState) {
                turretAng.setPosition(0.5);
                turretAng2.setPosition(0.5);
            }

            //seteaza camera sa se uite la intake cand nu lansam
            if(!turretState && !relocState)
                camera.setPosition(balls);

            //relocalizare
            if (previousGamepad1.dpad_up && !currentGamepad1.dpad_up)
                follower.setPose(new Pose(144 - 8.5, 0 + 8.5, Math.toRadians(90)));

            if(previousGamepad1.dpad_left && !currentGamepad1.dpad_left){
                //blue
                //cadran 1
                if(pose.x() > 72 && pose.y() < 72)
                    follower.setPose(new Pose(144 - 8.5, 0 + 8.5, Math.toRadians(90)));
                //cadran 2
                if(pose.x() > 72 && pose.y() > 72)
                    follower.setPose(new Pose(144 - 8.5, 144 - 8.5, Math.toRadians(-90)));
                //red
                //cadran 3
                if(pose.x() < 72 && pose.y() < 72)
                    follower.setPose(new Pose(0 + 8.5, 0 + 8.5, Math.toRadians(90)));
                //cadran 4
                if(pose.x() < 72 && pose.y() > 72)
                    follower.setPose(new Pose(0 + 8.5, 144 - 8.5, Math.toRadians(-90)));
            }

            //relocalizare cu camera
            if (previousGamepad1.right_stick_button && !currentGamepad1.right_stick_button) {
                relocState = true;
                vedere.alegcebilevreau(2);
                pipeTimer.start();
                camera.setPosition(hive);
            }

            if (relocState && pipeTimer.done()) {
                LLResult rezultat = vedere.getRezultat();

                if (rezultat != null && rezultat.getBotposeTagCount() >= 2) {
                    Pose3D pozitie = rezultat.getBotpose();
                    Position p = pozitie.getPosition().toUnit(DistanceUnit.INCH);
                    double heading = pozitie.getOrientation().getYaw(AngleUnit.RADIANS);

                    follower.setPose(new Pose(p.y + 72, 72 - p.x, heading - Math.PI / 2));
                }

                relocState = false;
                vedere.alegcebilevreau(0);
            }

            //tintire catre hive in functie de pozitia robotului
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
                intakeRState = false;
                intakeState = !intakeState;
            }
            if(intakeState)
                intake.setPower(1);
            else if(!intakeRState)
                intake.setPower(idleInt);

            //opreste intake odata ce avem nr maxim de bile
            if(vedere.NrBile() >= 4)
                intakeState = false;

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

                    lookState = true;
                    turretState = true;

                    camera.setPosition(hive);

                    if(turretAtTarget && Math.abs(angle) <= 120)
                        transferState = true;
                }else {
                    lookState = false;
                    turretState = false;
                    transferState = false;
                }

                //tureta
                if(turretState) {
                    // LUT: distanta -> viteza.
                    turretSpeed = 2.7762 * dist + 878.07639;

                    //  LUT: viteza -> pozitia rampei. (foloseste target speed pana ajunge la target si dupa ajusteaza dynamic)
                    rampPos = 0.00435 * turretSpeed - 3.855;

                    controller.setPIDF(kP, kI, kD, kF);
                    turret.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());
                    turret2.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());

                    rampaAng.setPosition(Math.clamp(rampPos, 0, 0.74));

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
            }else {
                if(previousGamepad1.right_trigger > 0.5) {
                    double turretTolerance = 25;
                    controller.setTolerance(turretTolerance);

                    turretSpeed = 1020;
                    rampPos = 0.00435 * turretSpeed - 3.855;

                    controller.setPIDF(kP, kI, kD, kF);
                    turret.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());
                    turret2.setPower(controller.calculate(turret.getVelocity(), turretSpeed) * 12.0 / battery.getVoltage());

                    rampaAng.setPosition(Math.clamp(rampPos, 0, 0.74));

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
                    turretAtTarget = false;
                }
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
            panelsTelemetry.addData("dist", dist);
            panelsTelemetry.addData("lopata", lopataState);
            panelsTelemetry.addData("lopataPos", lopataPos);
            panelsTelemetry.update(telemetry);
        }

        vedere.close();
    }
}