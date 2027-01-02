package org.firstinspires.ftc.teamcode.commands;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.InstantCommand;

public class Reloc extends InstantCommand {
    public Reloc(Follower follower) {
        super(() -> follower.setPose(new Pose(144 - 8.5, 0 + 8.5, Math.toRadians(90))));
    }
}