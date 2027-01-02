package org.firstinspires.ftc.teamcode.commands;

import static org.firstinspires.ftc.teamcode.pedro.PoseStorage.pose;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.InstantCommand;

public class RelocAllience extends InstantCommand {
    private final Follower follower;

    public RelocAllience(Follower follower) { this.follower = follower; }

    @Override
    public void initialize() {
        Pose pose = follower.pose();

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
}
