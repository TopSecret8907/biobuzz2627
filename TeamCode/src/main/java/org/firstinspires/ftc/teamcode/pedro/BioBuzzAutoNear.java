package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BioBuzz Near", group = "BioBuzz")
public class BioBuzzAutoNear extends BioBuzzAuto {

    private static final double HEADING = Math.PI / 2;
    private static final double APPROACH_SPEED_IN_PER_SECOND = 14.0;
    private static final double PARK_SPEED_IN_PER_SECOND = 16.0;
    private static final Pose START = new Pose(59, 136, HEADING);
    private static final Pose LAUNCH = new Pose(59, 120, HEADING);
    private static final Pose PARK = new Pose(10, 118, HEADING);

    public BioBuzzAutoNear() {
        super(StartPosition.NEAR, START, LAUNCH, PARK);
    }

    @Override
    protected boolean driveOnly() {
        return true;
    }

    @Override
    protected Path buildApproachPath() {
        return driveTestLine(START, LAUNCH, APPROACH_SPEED_IN_PER_SECOND);
    }

    @Override
    protected Path buildParkingPath(Pose from) {
        return driveTestLine(from, PARK, PARK_SPEED_IN_PER_SECOND);
    }

    private static Path driveTestLine(Pose from, Pose to, double speedInchesPerSecond) {
        return Paths.line(from, to).constant(HEADING)
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(speedInchesPerSecond));
    }
}
