package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;

@Configurable
public class FilteredLocalizer implements Localizer {
    public static double maxJump = 10;

    private final Localizer odometry;
    private MotionState last;

    public FilteredLocalizer(Localizer odometry) {
        this.odometry = odometry;
        last = odometry.state();
    }

    private boolean isValid() { return odometry.pose().distance(last.pose()) < maxJump; }

    @Override
    public void update() {
        odometry.update();

        if (isValid()) last = odometry.state();
    }

    @Override
    public MotionState state() { return last; }

    @Override
    public void setPose(Pose pose) {
        odometry.setPose(pose);
        last = last.withPose(pose);
    }

    @Override
    public void reset() {
        odometry.reset();
        odometry.update();
        setPose(odometry.pose());
    }
}