package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

/** Independent lifecycle, using the existing Near approach and parking paths. */
@Config
public abstract class BioBuzzAutoFlowerCycle extends BioBuzzAutoNear {
    private static final double AUTO_STOP_SECONDS = 29.5;
    private static final double FLYWHEEL_TOLERANCE = 18;

    // HSV hue in degrees, based on the observed reading with four balls loaded.
    public static double FULL_HUE_MIN = 55;
    public static double FULL_HUE_MAX = 60;
    // Only time with the launcher feeding counts toward this duration.
    public static double LAUNCH_FEED_SECONDS = 4;
    // Estimated red-side top-wall flower pickup pose. Blue rotates 180 degrees.
    public static double RED_FLOWER_X = 48;
    public static double RED_FLOWER_Y = 132;
    public static double PICKUP_SPEED_IN_PER_SECOND = 8;
    // Allows a partial pickup to proceed to the second shot if the hopper never fills.
    public static double COLLECTION_WAIT_SECONDS = 2.5;

    private enum Phase {
        READY, APPROACH, PRELOAD_LAUNCH, TO_FLOWER, COLLECTING,
        RETURN_TO_LAUNCH, SECOND_LAUNCH, PARKING, COMPLETE, AUTO_TIMED_OUT
    }

    private final Alliance cycleAlliance;
    private final String hiveTarget;
    private final ElapsedTime cycleTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final BioBuzzPollenCounter pollen = new BioBuzzPollenCounter();
    private Phase phase = Phase.READY;
    private String status = "Waiting for START";
    private Follower cycleFollower;
    private BioBuzzMechanisms cycleMechanisms;
    private BioBuzzHiveVision hive;
    private BioBuzzAutoFieldView cycleFieldView;
    private Path cycleApproach;
    private Pose flowerPose;
    private boolean feeding;
    private boolean collecting;
    private double completedFeedSeconds;

    protected BioBuzzAutoFlowerCycle(Alliance alliance) {
        super(alliance, alliance == Alliance.RED ? HiveSide.SCORING : HiveSide.AUDIENCE);
        cycleAlliance = alliance;
        hiveTarget = alliance.name() + " "
                + (alliance == Alliance.RED ? HiveSide.SCORING : HiveSide.AUDIENCE).name();
    }

    @Override
    public void init() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        tel = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        tel.log().setCapacity(30);
        cycleFollower = BiobuzzConstants.create(hardwareMap);
        cycleFollower.setPose(startPose);
        cycleMechanisms = new BioBuzzMechanisms(hardwareMap);
        cycleMechanisms.initialize();
        cycleMechanisms.configureForAutonomous();
        stopMechanisms();
        samplePollen();
        hive = new BioBuzzHiveVision(hardwareMap, hiveTarget);
        cycleApproach = buildApproachPath();
        flowerPose = cycleAlliance.fromRed(new Pose(RED_FLOWER_X, RED_FLOWER_Y, Math.PI / 2));
        cycleFieldView = new BioBuzzAutoFieldView(dashboard, cycleApproach,
                buildParkingPath(launchPose), parkingControlPoint());
        reportCycleTelemetry();
    }

    @Override
    public void init_loop() {
        cycleFollower.update();
        samplePollen();
        hive.update();
        reportCycleTelemetry();
    }

    @Override
    public void start() {
        cycleTimer.reset();
        cycleFollower.setPose(startPose);
        cycleFollower.follow(cycleApproach);
        enterPhase(Phase.APPROACH, "Following the existing Near approach");
    }

    @Override
    public void loop() {
        if (cycleTimer.seconds() >= AUTO_STOP_SECONDS) {
            if (phase != Phase.COMPLETE && phase != Phase.AUTO_TIMED_OUT) {
                finishCycle(Phase.AUTO_TIMED_OUT, "Auto time limit reached");
            }
            reportCycleTelemetry();
            return;
        }

        cycleFollower.update();
        samplePollen();
        hive.update();

        if (phase != Phase.PARKING && phase != Phase.COMPLETE
                && cycleTimer.seconds() >= StartPosition.NEAR.parkingDeadlineSeconds) {
            park("Near parking deadline reached");
            reportCycleTelemetry();
            return;
        }

        switch (phase) {
            case APPROACH:
                if (!cycleFollower.isBusy()) {
                    beginLaunch(Phase.PRELOAD_LAUNCH);
                }
                break;
            case PRELOAD_LAUNCH:
                updateLaunch(true);
                break;
            case TO_FLOWER:
            case COLLECTING:
                // Stop the intake on the first full reading while the hue settles.
                setCollecting(!pollen.hasFullReading());
                if (pollen.isFull()) {
                    returnToLaunch("Hopper full. Returning to launch");
                } else if (phase == Phase.TO_FLOWER && !cycleFollower.isBusy()) {
                    stopCycleDrive();
                    enterPhase(Phase.COLLECTING, "Collecting from the flower");
                } else if (phase == Phase.COLLECTING
                        && phaseTimer.seconds() >= COLLECTION_WAIT_SECONDS) {
                    returnToLaunch("Pickup time elapsed. Returning to launch");
                }
                break;
            case RETURN_TO_LAUNCH:
                if (!cycleFollower.isBusy()) {
                    beginLaunch(Phase.SECOND_LAUNCH);
                }
                break;
            case SECOND_LAUNCH:
                updateLaunch(false);
                break;
            case PARKING:
                if (!cycleFollower.isBusy()) {
                    finishCycle(Phase.COMPLETE, "Parking path complete");
                }
                break;
            case READY:
            case COMPLETE:
            case AUTO_TIMED_OUT:
                break;
        }
        reportCycleTelemetry();
    }

    private void beginLaunch(Phase launchPhase) {
        stopCycleDrive();
        if (hive.isUnavailable()) {
            park("Webcam unavailable");
            return;
        }
        hive.reset();
        completedFeedSeconds = 0;
        cycleMechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY);
        enterPhase(launchPhase, "Waiting for upright Hive and flywheel speed");
    }

    private void updateLaunch(boolean preloads) {
        if (hive.isUnavailable()) {
            park("Webcam unavailable");
            return;
        }
        double feedSeconds = completedFeedSeconds + (feeding ? feedTimer.seconds() : 0);
        if (feedSeconds >= LAUNCH_FEED_SECONDS) {
            if (preloads && !pollen.isFull()) {
                beginPickup();
            } else {
                park(preloads ? "Hopper still reads full after preload launch"
                        : "Second launch feed complete");
            }
            return;
        }

        // A lost tag alone does not indicate that the Hive moved.
        if (preloads && feedSeconds > 0 && hive.hasDetection() && !hive.isUp()
                && !pollen.hasFullReading()) {
            beginPickup();
            return;
        }

        boolean readyToFeed = hive.isUp()
                && Math.abs(BioBuzzMechanisms.LAUNCH_VELOCITY
                - cycleMechanisms.getFlywheelVelocity()) <= FLYWHEEL_TOLERANCE;
        setFeeding(readyToFeed);
        status = readyToFeed ? "Feeding" : "Waiting for upright Hive and flywheel speed";
    }

    private void beginPickup() {
        stopMechanisms();
        followCyclePath(buildFlowerPath(cycleFollower.pose(), flowerPose));
        setCollecting(!pollen.hasFullReading());
        enterPhase(Phase.TO_FLOWER, "Moving to the nearby flower");
    }

    private void returnToLaunch(String reason) {
        setCollecting(false);
        followCyclePath(buildFlowerPath(cycleFollower.pose(), launchPose));
        enterPhase(Phase.RETURN_TO_LAUNCH, reason);
    }

    private Path buildFlowerPath(Pose from, Pose to) {
        // Both endpoints are near the same perimeter. Keep the existing chassis heading.
        return Paths.line(from, to).constant(startPose.heading())
                .with(BiobuzzConstants.foresightConfig.maxVelocityConstraint.at(PICKUP_SPEED_IN_PER_SECOND));
    }

    private void followCyclePath(Path path) {
        stopCycleDrive();
        cycleFieldView.setRoute(path, buildParkingPath(path.endPose()), parkingControlPoint());
        cycleFollower.follow(path);
    }

    private void setFeeding(boolean enabled) {
        if (feeding == enabled) {
            return;
        }
        feeding = enabled;
        if (enabled) {
            cycleMechanisms.startFeedingLauncher();
            feedTimer.reset();
        } else {
            completedFeedSeconds += feedTimer.seconds();
            cycleMechanisms.stopFeedingLauncher();
        }
    }

    private void setCollecting(boolean enabled) {
        if (collecting == enabled) {
            return;
        }
        collecting = enabled;
        cycleMechanisms.setFlowerWedgeLowered(enabled);
        if (enabled) {
            cycleMechanisms.setIntake(DcMotor.Direction.REVERSE, 1);
            cycleMechanisms.setTransfer(DcMotor.Direction.FORWARD, 1);
        } else {
            cycleMechanisms.stopIntake();
            cycleMechanisms.stopTransfer();
        }
    }

    private void stopMechanisms() {
        feeding = false;
        collecting = false;
        cycleMechanisms.stopFeedingLauncher();
        cycleMechanisms.stopFlywheel();
        cycleMechanisms.stopIntake();
        cycleMechanisms.setFlowerWedgeLowered(false);
    }

    private void park(String reason) {
        stopMechanisms();
        if (cycleFollower.pose().distance(parkPose) == 0) {
            finishCycle(Phase.COMPLETE, reason);
            return;
        }
        followCyclePath(buildParkingPath(cycleFollower.pose()));
        enterPhase(Phase.PARKING, reason);
    }

    private void finishCycle(Phase result, String reason) {
        stopCycleDrive();
        stopMechanisms();
        enterPhase(result, reason);
    }

    private void stopCycleDrive() {
        cycleFollower.stop();
        cycleFollower.drivetrain.stop();
    }

    private void enterPhase(Phase next, String reason) {
        tel.log().add("%.1fs %s -> %s: %s", cycleTimer.seconds(), phase, next, reason);
        phase = next;
        status = reason;
        phaseTimer.reset();
    }

    private void samplePollen() {
        pollen.update(cycleMechanisms.getColor(), FULL_HUE_MIN, FULL_HUE_MAX);
    }

    private void reportCycleTelemetry() {
        tel.addData("Experimental Auto", "%s Near flower cycle", cycleAlliance);
        tel.addData("Phase", phase);
        tel.addData("Status", status);
        tel.addData("Color hue (deg)", "%.1f", pollen.getHue());
        tel.addData("Full hue range (deg)", "%.1f to %.1f", FULL_HUE_MIN, FULL_HUE_MAX);
        tel.addData("Hopper", pollen.isFull() ? "Full"
                : pollen.hasFullReading() ? "Confirming full" : "Outside full hue range");
        if (phase == Phase.READY) {
            tel.addLine("Check hue with an empty, partially loaded, and full hopper.");
            tel.addLine("Flower position is an estimate. Confirm pickup alignment before a full run.");
        }
        tel.addData("Hive target", hiveTarget);
        tel.addData("Hive camera", hive.getStatus());
        tel.addData("Hive upright", hive.isUp());
        tel.addData("Flywheel velocity", cycleMechanisms.getFlywheelVelocity());
        double elapsed = phase == Phase.READY ? 0 : cycleTimer.seconds();
        tel.addData("Seconds until parking", "%.1f",
                Math.max(0, StartPosition.NEAR.parkingDeadlineSeconds - elapsed));
        tel.addData("AUTO seconds remaining", "%.1f", Math.max(0, AUTO_STOP_SECONDS - elapsed));
        tel.update();
        cycleFieldView.update(cycleFollower.pose());
    }

    @Override
    public void stop() {
        if (cycleFollower != null) {
            stopCycleDrive();
        }
        if (cycleMechanisms != null) {
            stopMechanisms();
        }
        if (hive != null) {
            hive.close();
        }
    }
}
