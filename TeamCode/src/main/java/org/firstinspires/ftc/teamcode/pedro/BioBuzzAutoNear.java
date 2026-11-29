package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BioBuzz Near", group = "BioBuzz")
public class BioBuzzAutoNear extends BioBuzzAuto {

    private static final double INWARD_DISTANCE_INCHES = 18.0;
    private static final double RIGHT_DISTANCE_INCHES = 49.0;
    private static final double APPROACH_SPEED_IN_PER_SECOND = 14.0;
    private static final double PARK_SPEED_IN_PER_SECOND = 16.0;

    // The launcher points opposite Pedro's chassis heading on this robot.
    private static final Pose START = new Pose(59, 136, Math.PI / 2);
    private static final Pose LAUNCH = START.withY(START.y() - INWARD_DISTANCE_INCHES);
    private static final Pose PARK = new Pose(LAUNCH.x() - RIGHT_DISTANCE_INCHES, LAUNCH.y(), 0.0);

    public BioBuzzAutoNear() {
        super(StartPosition.NEAR, START, LAUNCH, PARK);
    }

    @Override
    protected boolean driveOnly() {
        return true;
    }

    @Override
    protected Path buildApproachPath() {
        return Paths.line(START, LAUNCH).constant(START.heading())
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(APPROACH_SPEED_IN_PER_SECOND));
    }

    @Override
    protected Path buildParkingPath(Pose from) {
        return Paths.line(from, PARK).reverseTangent()
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(PARK_SPEED_IN_PER_SECOND));
    }
}
