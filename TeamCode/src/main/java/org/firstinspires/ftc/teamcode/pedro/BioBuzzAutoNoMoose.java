package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

public abstract class BioBuzzAutoNoMoose extends OpMode {
    private static final boolean DRIVE_ONLY = false;
    static final double FIELD_SIZE_INCHES = 144.0;
    private static final double AUTO_STOP_SECONDS = 29.5;
    private static final double FLYWHEEL_TOLERANCE = 18;
    private static final String WEBCAM_NAME = "Webcam 1";
    private static final long MAX_HIVE_FRAME_AGE_NANOS = TimeUnit.MILLISECONDS.toNanos(250);

    protected enum Alliance {
        RED, BLUE;

        Pose fromRed(Pose redPose) {
            if (this == RED) {
                return redPose;
            }
            // The blue route is rotated 180 degrees about the center of the field.
            return new Pose(FIELD_SIZE_INCHES - redPose.x(), FIELD_SIZE_INCHES - redPose.y(),
                    Angle.normalize(redPose.heading() + Math.PI));
        }
    }

    protected enum StartPosition {
        // Seconds reserved for the parking path.
        NEAR(3.0), FAR(7.0);

        final double parkingDeadlineSeconds;

        StartPosition(double parkingReserveSeconds) {
            parkingDeadlineSeconds = AUTO_STOP_SECONDS - parkingReserveSeconds;
        }
    }

    protected enum HiveSide {AUDIENCE, SCORING}

    private enum State {
        READY, APPROACH, WAITING_TO_LAUNCH, FEEDING, PARKING, COMPLETE, AUTO_TIMED_OUT;

        boolean isBeforeParking() {
            return this == APPROACH || this == WAITING_TO_LAUNCH || this == FEEDING;
        }
    }

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final Alliance alliance;
    private final StartPosition route;
    protected final Pose startPose;
    protected final Pose launchPose;
    protected final Pose parkPose;
    private final String hiveClusterName;
    private State state = State.READY;
    private String stateReason;
    private String launchResult;
    private Follower follower;
    private BioBuzzMechanisms mechanisms;
    private Path approachPath;
    private BioBuzzAutoFieldView fieldView;
    private GoBildaPinpointDriver driveTestPinpoint;
    private int initialXPodTicks;
    private int initialYPodTicks;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private AprilTagClusterDetection hiveDetection;
    private long launchCheckStartedNanos;

    private double approachSeconds = -1;
    private double launchSeconds = -1;
    private double parkingSeconds = -1;

    MultipleTelemetry tel;

    protected BioBuzzAutoNoMoose(Alliance alliance, StartPosition route, HiveSide hiveSide,
                                 Pose redStart, Pose redLaunch, Pose redPark) {
        this.alliance = alliance;
        this.route = route;
        startPose = alliance.fromRed(redStart);
        launchPose = alliance.fromRed(redLaunch);
        parkPose = alliance.fromRed(redPark);
        hiveClusterName = alliance.name() + " " + hiveSide.name();
    }

    protected abstract Path buildApproachPath();

    protected abstract Path buildParkingPath(Pose from);

    /**
     * The curve control point for the parking path, if it uses one. Null for a straight line.
     */
    protected Pose parkingControlPoint() {
        return null;
    }

    @Override
    public void init() {
        state = State.READY;
        approachSeconds = -1;
        launchSeconds = -1;
        parkingSeconds = -1;
        stateReason = "Waiting for START";
        launchResult = null;
        hiveDetection = null;
        FtcDashboard dashboard = FtcDashboard.getInstance();
        tel = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        tel.log().setCapacity(100);
        approachPath = buildApproachPath();
        fieldView = new BioBuzzAutoFieldView(dashboard, approachPath, buildParkingPath(launchPose), parkingControlPoint());
        follower = BiobuzzConstants.create(hardwareMap);
        follower.setPose(startPose);
        if (DRIVE_ONLY) {
            driveTestPinpoint = hardwareMap.get(GoBildaPinpointDriver.class, BiobuzzConstants.pinpointConfig.name.get());
            driveTestPinpoint.update();
            initialXPodTicks = driveTestPinpoint.getEncoderX();
            initialYPodTicks = driveTestPinpoint.getEncoderY();
        }
        mechanisms = new BioBuzzMechanisms(hardwareMap);
        mechanisms.initialize();
        mechanisms.configureForAutonomous();
        stopLauncher();
        mechanisms.stopIntake();
        if (!DRIVE_ONLY) {
            initHiveVision();
        }
        fieldView.show(startPose);
        reportTelemetry();
    }

    @Override
    public void init_loop() {
        follower.update();
        updateHiveDetection();
        reportTelemetry();
    }

    @Override
    public void start() {
        autoTimer.reset();
        follower.setPose(startPose);
        follower.follow(approachPath);
        enter(State.APPROACH, "Start pressed");
    }

    @Override
    public void loop() {
        double autoSeconds = autoTimer.seconds();
        // Stop outputs before the 30-second AUTO ends, including if a stage runs late.
        if (autoSeconds >= AUTO_STOP_SECONDS) {
            if (state != State.COMPLETE && state != State.AUTO_TIMED_OUT) {
                finish(State.AUTO_TIMED_OUT, "Auto time limit reached");
            }
            reportTelemetry();
            return;
        }

        follower.update();
        updateHiveDetection();

        if (state.isBeforeParking() && autoSeconds >= route.parkingDeadlineSeconds) {
            parkFromCurrentPose("Parking deadline reached, launch window ended");
            reportTelemetry();
            return;
        }

        switch (state) {
            case APPROACH:
                if (!follower.isBusy()) {
                    if (DRIVE_ONLY) {
                        parkFromCurrentPose("Approach complete, parking");
                    } else if (visionPortal == null
                            || visionPortal.getCameraState() == VisionPortal.CameraState.ERROR) {
                        parkFromCurrentPose("Webcam unavailable, launch skipped");
                    } else {
                        stopDrive();
                        launchCheckStartedNanos = System.nanoTime();
                        hiveDetection = null;
                        mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY);
                        enter(State.WAITING_TO_LAUNCH, "Waiting for upright Hive and flywheel speed");
                    }
                }
                break;

            case WAITING_TO_LAUNCH:
                boolean readyToFeed = hiveIsUp() && Math.abs(BioBuzzMechanisms.LAUNCH_VELOCITY
                        - mechanisms.getFlywheelVelocity()) <= FLYWHEEL_TOLERANCE;
                if (readyToFeed) {
                    mechanisms.startFeedingLauncher();
                    enter(State.FEEDING, "Upright Hive confirmed and flywheel ready");
                }
                break;

            case FEEDING:
                // Match the earlier launch behavior: allow speed to recover under ball load.
                if (!hiveIsUp()) {
                    mechanisms.stopFeedingLauncher();
                    enter(State.WAITING_TO_LAUNCH, "Feeding paused, upright Hive no longer confirmed");
                }
                break;

            case PARKING:
                if (!follower.isBusy()) {
                    finish(State.COMPLETE, "Parking path complete");
                }
                break;

            case READY:
            case COMPLETE:
            case AUTO_TIMED_OUT:
                break;
        }

        reportTelemetry();
    }

    private void initHiveVision() {
        try {
            WebcamName webcam = hardwareMap.tryGet(WebcamName.class, WEBCAM_NAME);
            if (webcam != null) {
                launchCheckStartedNanos = System.nanoTime();
                aprilTag = new AprilTagProcessor.Builder()
                        .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                        .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                        .build();
                visionPortal = new VisionPortal.Builder()
                        .setCamera(webcam)
                        .addProcessor(aprilTag)
                        .build();
            }
        } catch (RuntimeException e) {
            RobotLog.ee("BioBuzzAuto", e, "Could not start the Hive webcam");
        }
    }

    private void updateHiveDetection() {
        if (visionPortal == null || visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            hiveDetection = null;
            return;
        }

        List<AprilTagDetection> detections = aprilTag.getFreshDetections();
        if (detections != null) {
            hiveDetection = null;
            for (AprilTagDetection detection : detections) {
                if (detection instanceof AprilTagClusterDetection && detection.ftcPose != null
                        && detection.frameAcquisitionNanoTime >= launchCheckStartedNanos) {
                    AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                    if (hiveClusterName.equals(cluster.metadata.name)) {
                        hiveDetection = cluster;
                        break;
                    }
                }
            }
        }
        if (hiveDetection != null
                && System.nanoTime() - hiveDetection.frameAcquisitionNanoTime > MAX_HIVE_FRAME_AGE_NANOS) {
            hiveDetection = null;
        }
    }

    private boolean hiveIsUp() {
        // With the camera upright, an upside-down cluster can be seen on the lowered cell.
        return hiveDetection != null
                //&& hiveDetection.ftcPose.roll > -7 && hiveDetection.ftcPose.roll < -5
                && hiveDetection.ftcPose.roll > -3.5 && hiveDetection.ftcPose.roll < -2.0
                && hiveClusterName.equals(hiveDetection.metadata.name);
    }

    private void enter(State nextState, String reason) {
        double elapsedSeconds = stateTimer.seconds();
        switch (state) {
            case APPROACH:
                approachSeconds = elapsedSeconds;
                break;
            case WAITING_TO_LAUNCH:
            case FEEDING:
                // Accumulate across every feeding pause and resume.
                launchSeconds = Math.max(0, launchSeconds) + elapsedSeconds;
                break;
            case PARKING:
                parkingSeconds = elapsedSeconds;
                break;
        }

        Pose pose = follower.pose();
        tel.log().add("%.1fs %s -> %s (%.1fs): %s @ %.1f, %.1f, %.0f deg",
                autoTimer.seconds(), state, nextState, state == State.READY ? 0 : elapsedSeconds,
                reason, pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        state = nextState;
        stateReason = reason;
        stateTimer.reset();
    }

    private void parkFromCurrentPose(String reason) {
        if (!DRIVE_ONLY) {
            launchResult = reason;
        }
        Pose currentPose = follower.pose();
        if (currentPose.distance(parkPose) == 0) {
            finish(State.COMPLETE, "Already at park");
            return;
        }
        stopDrive();
        stopLauncher();
        Path parkingPath = buildParkingPath(currentPose);
        fieldView.setRoute(approachPath, parkingPath, parkingControlPoint());
        follower.follow(parkingPath);
        enter(State.PARKING, reason);
    }

    private void finish(State result, String reason) {
        stopDrive();
        stopLauncher();
        enter(result, reason);
    }

    private void stopDrive() {
        follower.stop();
        follower.drivetrain.stop();
    }

    private void stopLauncher() {
        mechanisms.stopFeedingLauncher();
        mechanisms.stopFlywheel();
    }

    private void reportTelemetry() {
        if (approachSeconds >= 0) {
            tel.addData("Approach time (s)", "%.2f", approachSeconds);
        }
        if (launchSeconds >= 0) {
            tel.addData("Launch window time (s)", "%.2f", launchSeconds);
        }
        if (parkingSeconds >= 0) {
            tel.addData("Parking time (s)", "%.2f", parkingSeconds);
        }

        tel.addData("Color", mechanisms.getColor());
        // coming to 60 when ball is there

        tel.addData("Alliance", alliance);
        tel.addData("Start relative to parking", route);
        tel.addData("Hive target", hiveClusterName);
        tel.addData("State", state);
        tel.addData(DRIVE_ONLY ? "Drive test status" : "Auto status", stateReason);
        tel.addData("Follower", "%s (busy: %b)", follower.mode(), follower.isBusy());
        if (state != State.READY) {
            tel.addData("Stage time (s)", "%.1f", stateTimer.seconds());
        }
        if (follower.following()) {
            tel.addData("Path progress", "%.0f%%, segment %d",
                    follower.completion() * 100, follower.pathIndex() + 1);
        }
        tel.addData("Launch target (in, deg)", "%.1f, %.1f, %.0f",
                launchPose.x(), launchPose.y(), Math.toDegrees(launchPose.heading()));
        tel.addData("Park target (in)", "%.1f, %.1f", parkPose.x(), parkPose.y());
        double elapsed = state == State.READY ? 0 : autoTimer.seconds();
        tel.addData("AUTO seconds remaining", "%.1f", Math.max(0, AUTO_STOP_SECONDS - elapsed));
        if (state.isBeforeParking()) {
            tel.addData("Seconds until parking deadline", "%.1f", Math.max(0, route.parkingDeadlineSeconds - elapsed));
        }
        if (!DRIVE_ONLY) {
            tel.addData("Hive camera", visionPortal == null ? "Webcam unavailable" : visionPortal.getCameraState());
            tel.addData("Fresh target Hive detected", hiveDetection != null);
            tel.addData("Hive upright", hiveIsUp());
            if (hiveDetection != null) {
                tel.addData("Hive roll (deg)", "%.2f", hiveDetection.ftcPose.roll);
                tel.addData("Hive frame age (ms)", "%.0f",
                        (System.nanoTime() - hiveDetection.frameAcquisitionNanoTime) / 1_000_000.0);
            }
            if (launchResult != null) {
                tel.addData("Launch result", launchResult);
            }
        }
        Pose pose = follower.pose();
        tel.addData("X (in)", pose.x());
        tel.addData("Y (in)", pose.y());
        tel.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        if (DRIVE_ONLY) {
            if (state == State.READY) {
                tel.addData("Pinpoint status", driveTestPinpoint.getDeviceStatus());
                tel.addData("Pinpoint X pod delta (ticks)", driveTestPinpoint.getEncoderX() - initialXPodTicks);
                tel.addData("Pinpoint Y pod delta (ticks)", driveTestPinpoint.getEncoderY() - initialYPodTicks);
            }
            tel.addData("From Start X (in)", "%.2f", pose.x() - startPose.x());
            tel.addData("From Start Y (in)", "%.2f", pose.y() - startPose.y());
            tel.addData("Distance to Launch (in)", "%.2f", pose.distance(launchPose));
            tel.addData("Distance to Park (in)", "%.2f", pose.distance(parkPose));
        }
        double flywheelVelocity = mechanisms.getFlywheelVelocity();
        tel.addData("Flywheel (ticks/s)", "%.0f", flywheelVelocity);
        if (state == State.WAITING_TO_LAUNCH || state == State.FEEDING) {
            tel.addData("Flywheel target", "%d +/- %.0f",
                    BioBuzzMechanisms.LAUNCH_VELOCITY, FLYWHEEL_TOLERANCE);
            boolean flywheelReady = Math.abs(BioBuzzMechanisms.LAUNCH_VELOCITY
                    - flywheelVelocity) <= FLYWHEEL_TOLERANCE;
            tel.addData("Flywheel within launch tolerance", flywheelReady);
            tel.addData("Flywheel speed error (ticks/s)", "%.0f",
                    Math.abs(BioBuzzMechanisms.LAUNCH_VELOCITY - flywheelVelocity));
            if (state == State.WAITING_TO_LAUNCH) {
                if (hiveDetection == null) {
                    tel.addData("Launch blocked by", "No fresh detection of " + hiveClusterName);
                } else if (!hiveIsUp()) {
                    tel.addData("Launch blocked by", "Hive roll must be strictly between -7 and -5 degrees");
                } else if (!flywheelReady) {
                    tel.addData("Launch blocked by", "Flywheel outside launch tolerance");
                } else {
                    tel.addData("Launch blocked by", "Ready; checking on next loop");
                }
            }
        }

        tel.update();
        fieldView.update(pose);
    }

    @Override
    public void stop() {
        if (follower != null) {
            stopDrive();
        }
        if (mechanisms != null) {
            stopLauncher();
            mechanisms.stopIntake();
        }
        if (visionPortal != null) {
            visionPortal.close();
            visionPortal = null;
        }
    }
}
// pregnant man emoji --> 🫃
