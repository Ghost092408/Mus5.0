package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static MecanumConfig driveConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("stangaFata");
        c.frontRightName.set("dreaptaFata");
        c.backLeftName.set("stangaSpate");
        c.backRightName.set("dreaptaSpate");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(144.829);
        c.yPodOffset.set(54.552);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.MM);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.6102322394621387);
                Controller secondaryTranslationalForward = Controller.proportional(0.22546450677551538);
                Controller primaryTranslationalLateral = Controller.proportional(5.906927383208917);
                Controller secondaryTranslationalLateral = Controller.proportional(2.1824518320891078);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014303992262122471));
                c.brake.set(Controller.proportionalFeedforward(0.0121583934228041));

                c.headingFeedback.set(Controller.proportional(8.714651308338116));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.06335875823050884, 0.007627529217229269));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1235362752545837, 0.09197911859657883));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014536246476750322, 0.0015073682448352983));

                c.maxAchievableForwardVelocity.set(75.1781642270993);
                c.maxAchievableStrafeVelocity.set(47.752222062169224);
                c.naturalForwardDeceleration.set(39.25114130881638);
                c.naturalStrafeDeceleration.set(90.28466346981713);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new FilteredLocalizer(new PinpointLocalizer(h, localizerConfig)),
                new Mecanum(h, driveConfig),
                new Foresight(foresightConfig)
        );
    }
}