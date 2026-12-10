package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public abstract class BioBuzzAutoFar extends BioBuzzAutoNoMoose {
    // inward distance went from 18 in to 10 in to 2 in
    private static final double INWARD_DISTANCE_INCHES = 2.0;
    private static final double APPROACH_SPEED_IN_PER_SECOND = 14.0;
    // park speed was 16.0 but didn't move. i changed it to 25.0 and now it does.
    // park speed was changed from 25 to 50
    private static final double PARK_SPEED_IN_PER_SECOND = 50.0;
// in the pedro pathing visualizer the length and width of the robot are:
// length: ?? width: ??

    public static final int AUTO_FAR_START_X = 56;
    public static final int AUTO_FAR_START_Y = 8;
    public static final double AUTO_FAR_RADIANS = Math.toRadians(270);
    // The launcher points opposite Pedro's chassis heading on this robot.
    private static final Pose RED_START = new Pose(AUTO_FAR_START_X, AUTO_FAR_START_Y, AUTO_FAR_RADIANS);
    private static final Pose RED_LAUNCH = new Pose(AUTO_FAR_START_X, AUTO_FAR_START_Y + INWARD_DISTANCE_INCHES, AUTO_FAR_RADIANS);
    private static final Pose RED_PARK = new Pose(12, 94, AUTO_FAR_RADIANS);
    // Pulled further still from the Hive's near corner (~47, 48). With this control
    // point the path's X has already dropped below the Hive's left edge (with ~34"
    // to spare) before its Y ever climbs up to the Hive's bottom edge, so the two
    // never overlap even before accounting for the robot's own footprint.
    private static final Pose RED_PARK_CONTROL = new Pose(23, 28, AUTO_FAR_RADIANS);

    private final Pose parkControl;

    protected BioBuzzAutoFar(Alliance alliance, HiveSide hiveSide) {
        super(alliance, StartPosition.FAR, hiveSide, RED_START, RED_LAUNCH, RED_PARK);
        parkControl = alliance.fromRed(RED_PARK_CONTROL);
    }

    @Override
    protected Pose parkingControlPoint() {
        return parkControl;
    }

    @Override
    protected Path buildApproachPath() {
        return Paths.line(startPose, launchPose).constant(startPose.heading())
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(APPROACH_SPEED_IN_PER_SECOND));
    }

    @Override
    protected Path buildParkingPath(Pose from) {
        // Bend around the Hive stand on the way to the Loading Zone. Heading is held
        // constant (not reverseTangent) so the chassis doesn't rotate through the turn -
        // the shot is already taken by this point, so there's no need to keep the
        // launcher/webcam end facing the direction of travel, and holding heading fixed
        // keeps the robot's footprint from swinging wider than the planned curve.
        return Paths.curve(from, parkControl, parkPose).constant(from.heading())
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(PARK_SPEED_IN_PER_SECOND));
    }
}
