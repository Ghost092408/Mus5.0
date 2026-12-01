package org.firstinspires.ftc.teamcode.teleOps.debug;

import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.flower;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.idleInt;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.idleTrans;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kP;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kI;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kD;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.kF;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive1yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2xC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.hive2yC;
import static org.firstinspires.ftc.teamcode.teleOps.debug.Test.headingTolerance;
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
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.Drawing;

import java.util.List;

@TeleOp
@Configurable
public class Test3 extends LinearOpMode {
    public static double turretSpeed = 0;
    public static double rampPos = 0.105;
    public static double distOffset = 0;
    public static double rampOffset = 0;
    public static double speedOffset = 0;

    // Repere masurate de tine, in sistemul cu originea la stanga-jos.
    private final Pose coltStangaJos = new Pose(0, 0, 0);
    private final Pose coltDreaptaJos = new Pose(125.8, 0, Math.toRadians(180));
    private final Pose coltDreaptaSus = new Pose(125.8, 125.6, Math.toRadians(180));
    private final Pose coltStangaSus = new Pose(0, 126.8, 0);
    private String ultimulColtResetat = "-";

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
//      ServoImplEx lopata = hardwareMap.get(ServoImplEx.class, "lopata");

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        Follower follower;
        Drawing.init();

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0));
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
        double dist = 0;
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

            // D-pad stanga: robotul este asezat fizic la reperul cadranului.
            if(currentGamepad1.dpad_left && !previousGamepad1.dpad_left) {
                ultimulColtResetat = reseteazaLaColt(follower);
                pose = follower.pose();
            }

            //sistem de miscare
            double y = -gamepad1.left_stick_y;
            double x = gamepad1.left_stick_x * 1.1; // Counteract imperfect strafing
            double rx = gamepad1.right_stick_x;

            double denominator = Math.max(Math.abs(y)+Math.abs(x)+Math.abs(rx), 1);
            double frontLeftPower = (y+x+rx)/denominator;
            double backLeftPower = (y-x+rx)/denominator;
            double frontRightPower = (y-x-rx)/denominator;
            double backRightPower = (y+x-rx)/denominator;

            //miscare
            if(previousGamepad1.touchpad && !currentGamepad1.touchpad)
                drivingState = !drivingState;
            if(drivingState && !lookState) {
                frontLeft.setPower(frontLeftPower);
                backLeft.setPower(backLeftPower);
                frontRight.setPower(frontRightPower);
                backRight.setPower(backRightPower);
            }

            //distanta pana la hive
            if(pose.x() < 72)
                dist = Math.sqrt((hive1xC-pose.x())*(hive1xC-pose.x())+(hive1yC-pose.y())*(hive1yC-pose.y())) + distOffset;
            else
                dist = Math.sqrt((hive2xC-pose.x())*(hive2xC-pose.x())+(hive2yC-pose.y())*(hive2yC-pose.y())) + distOffset;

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
                transfer.setPower(idleTrans);

            //reverse intake & transfer
            if(previousGamepad1.b && !currentGamepad1.b) {
                intakeState = false;
                transferState = false;
                intakeRState = !intakeRState;
            }
            if(intakeRState) {
                intake.setPower(-1);
                transfer.setPower(-1);
            }

//         //lopata
//         if(previousGamepad1.dpad_down && !currentGamepad1.dpad_down)
//            lopataState = !lopataState;
//         if(lopataState)
//            lopata.setPosition(flower);
//         else
//            lopata.setPosition(rest);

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
                turretSpeed = 4.857142857 * dist
                        + 1282.571428571
                        + speedOffset;

                // LUT: viteza -> pozitia rampei.
                rampPos = 0.000978595890 * (turretSpeed - speedOffset)
                        - 1.287363013699
                        + rampOffset;

                if(!controller.atSetPoint())
                    controller.setPIDF(kP, kI, kD, kF);
                else
                    controller.setPIDF(0, 0, 0, kF);

                turret.setPower(
                        controller.calculate(turret.getVelocity(), turretSpeed)
                                * 12.0 / battery.getVoltage()
                );

                turret2.setPower(
                        controller.calculate(turret.getVelocity(), turretSpeed)
                                * 12.0 / battery.getVoltage()
                );

                rampaAng.setPosition(Math.clamp(rampPos, 0.105, 0.5));

                // Timpul pana cand ajunge prima data la viteza ceruta.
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
                if(pose.x() < 72) {
                    angle = Math.toDegrees(Math.atan2(hive1yC-pose.y(), hive1xC-pose.x()));
                    Drawing.drawPoint(hive1xC, hive1yC);
                } else {
                    angle = Math.toDegrees(Math.atan2(hive2yC-pose.y(), hive2xC-pose.x()));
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
            panelsTelemetry.addData("Ultimul colt resetat", ultimulColtResetat);
            panelsTelemetry.update(telemetry);
        }
    }

    private String reseteazaLaColt(Follower follower) {
        Pose estimata = follower.pose();

        if(!Double.isFinite(estimata.x()) || !Double.isFinite(estimata.y())) {
            return "Reset refuzat: pozitie invalida";
        }

        double mijlocX = (coltStangaJos.x() + coltDreaptaJos.x()) / 2.0;
        double mijlocY = (coltStangaJos.y() + coltDreaptaJos.y()
                + coltStangaSus.y() + coltDreaptaSus.y()) / 4.0;

        boolean dreapta = estimata.x() >= mijlocX;
        boolean sus = estimata.y() >= mijlocY;

        Pose reper;
        String nume;

        if(dreapta) {
            if(sus) {
                reper = coltDreaptaSus;
                nume = "Dreapta sus";
            } else {
                reper = coltDreaptaJos;
                nume = "Dreapta jos";
            }
        } else {
            if(sus) {
                reper = coltStangaSus;
                nume = "Stanga sus";
            } else {
                reper = coltStangaJos;
                nume = "Stanga jos";
            }
        }

        follower.setPose(reper);
        return nume;
    }

}

