package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public abstract class BioBuzzAutoNear extends BioBuzzAuto {

    private static final double INWARD_DISTANCE_INCHES = 18.0;
    private static final double RIGHT_DISTANCE_INCHES = 49.0;
    private static final double APPROACH_SPEED_IN_PER_SECOND = 14.0;
    private static final double PARK_SPEED_IN_PER_SECOND = 16.0;

    // The launcher points opposite Pedro's chassis heading on this robot.
    private static final Pose RED_START = new Pose(59, 136, Math.PI / 2);
    private static final Pose RED_LAUNCH = RED_START.withY(RED_START.y() - INWARD_DISTANCE_INCHES);
    private static final Pose RED_PARK = new Pose(RED_LAUNCH.x() - RIGHT_DISTANCE_INCHES, RED_LAUNCH.y());

    protected BioBuzzAutoNear(Alliance alliance, HiveSide hiveSide) {
        super(alliance, StartPosition.NEAR, hiveSide, RED_START, RED_LAUNCH, RED_PARK);
    }

    @Override
    protected boolean driveOnly() {
        return true;
    }

    @Override
    protected Path buildApproachPath() {
        return Paths.line(startPose, launchPose).constant(startPose.heading())
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(APPROACH_SPEED_IN_PER_SECOND));
    }

    @Override
    protected Path buildParkingPath(Pose from) {
        return Paths.line(from, parkPose).reverseTangent()
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(PARK_SPEED_IN_PER_SECOND));
    }
}
