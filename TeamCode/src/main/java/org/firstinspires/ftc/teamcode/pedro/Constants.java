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
      c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
      c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
      c.globalDistanceUnit.set(DistanceUnit.INCH);
      c.offsetUnits.set(DistanceUnit.MM);
   });
   
   public static ForesightConfig foresightConfig = new ForesightConfig(
      c -> {
         Controller primaryTranslationalForward = Controller.proportional(0.4158319367423333);
         Controller secondaryTranslationalForward = Controller.proportional(0.15363878939230388);
         Controller primaryTranslationalLateral = Controller.proportional(0.8199947323141249);
         Controller secondaryTranslationalLateral = Controller.proportional(0.3029661429272873);
         
         c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
         c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
         
         c.coast.set(Controller.proportionalFeedforward(0.010897569256738847));
         c.brake.set(Controller.proportionalFeedforward(0.00926293386822802));
         
         c.headingFeedback.set(Controller.proportional(8.714651308338116));
         c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07099138632560693, 0.007150203956229138));
         
         c.linearBrakeCoefficients.set(Matrix.diag(0.18099388169837521, 0.06738784555503374));
         c.quadraticBrakeCoefficients.set(Matrix.diag(4.5190318872683E-4, 0.0023295487788114523));
         
         c.maxAchievableForwardVelocity.set(64.6658807910331);
         c.maxAchievableStrafeVelocity.set(50.76728452074611);
         c.naturalForwardDeceleration.set(29.64892773593056);
         c.naturalStrafeDeceleration.set(66.00542880691086);
      }
   );
   
   public static Follower create(HardwareMap h) {
      return new Follower(
         new PinpointLocalizer(h, localizerConfig),
         new Mecanum(h, driveConfig),
         new Foresight(foresightConfig)
      );
   }
}