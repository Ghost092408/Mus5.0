
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Pose Logging TeleOp")
public class PoseLoggingTeleOp extends LinearOpMode {

    @Override
    public void runOpMode() {

        PoseLogger logger =
                new PoseLogger("192.168.1.132");

        // Initialize your localization system here.

        waitForStart();

        logger.start();

        while (opModeIsActive()) {

            // Replace these with your actual
            // localization calculations.

            double x = 0;
            double y = 0;
            double heading = 0;

            // Update localization BEFORE logging.
            // updateLocalization();

            // Get the latest pose here.

            logger.logPose(x, y, heading);

            telemetry.addData("X", x);
            telemetry.addData("Y", y);
            telemetry.addData("Heading", heading);

            telemetry.update();
        }

        logger.stop();
    }
}
