package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "BioBuzz Far", group = "BioBuzz")
public class BioBuzzAutoFar extends BioBuzzAuto {
    private static final double INWARD_DISTANCE_INCHES = 18.0;
    private static final double APPROACH_SPEED_IN_PER_SECOND = 14.0;
    private static final double PARK_SPEED_IN_PER_SECOND = 16.0;

    // The launcher points opposite Pedro's chassis heading on this robot.
    private static final Pose START = new Pose(56, 8, Math.toRadians(270));
    private static final Pose LAUNCH = START.withY(START.y() + INWARD_DISTANCE_INCHES);
    private static final Pose PARK = new Pose(10, 100);
    private static final Pose PARK_CONTROL = new Pose(16, 52);

    public BioBuzzAutoFar() {
        super(StartPosition.FAR, START, LAUNCH, PARK);
    }

    @Override
    protected Path buildApproachPath() {
        return Paths.line(START, LAUNCH).constant(START.heading())
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(APPROACH_SPEED_IN_PER_SECOND));
    }

    @Override
    protected Path buildParkingPath(Pose from) {
        // Bend left of the Hive stand on the way to the red Loading Zone.
        return Paths.curve(from, PARK_CONTROL, PARK).reverseTangent()
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(PARK_SPEED_IN_PER_SECOND));
    }

    @Override
    protected boolean driveOnly() {
        return true;
    }
}
