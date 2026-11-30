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

public abstract class BioBuzzAuto extends OpMode {
    static final double FIELD_SIZE_INCHES = 144.0;
    private static final double APPROACH_TIMEOUT_SECONDS = 4.0;
    private static final double TURN_TIMEOUT_SECONDS = 4.0;
    private static final double TURN_TOLERANCE_RADIANS = Math.toRadians(5.0);
    private static final double PARKING_TIMEOUT_SECONDS = 14.0;
    private static final double AUTO_STOP_SECONDS = 29.5;
    private static final double LAUNCH_READY_TIMEOUT_SECONDS = 5.0;
    private static final double FLYWHEEL_TOLERANCE = 75;
    private static final String WEBCAM_NAME = "Webcam 1";
    private static final long MAX_HIVE_FRAME_AGE_NANOS = TimeUnit.MILLISECONDS.toNanos(250);

    // Timed feed for four preloads. Tune on the robot with a full load.
    private static final double FEED_SECONDS = 4.0;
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

    protected enum StartPosition { FAR, NEAR }
    protected enum HiveSide { AUDIENCE, SCORING }

    private enum State {
        READY(0), APPROACH(APPROACH_TIMEOUT_SECONDS), WAITING_TO_LAUNCH(LAUNCH_READY_TIMEOUT_SECONDS),
        FEEDING(FEED_SECONDS), TURNING_TO_PARK(TURN_TIMEOUT_SECONDS),
        PARKING(PARKING_TIMEOUT_SECONDS), COMPLETE(0), PATH_TIMED_OUT(0), AUTO_TIMED_OUT(0);

        final double durationLimit;

        State(double durationLimit) {
            this.durationLimit = durationLimit;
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
    private Path parkingPath;
    private BioBuzzAutoFieldView fieldView;
    private GoBildaPinpointDriver driveTestPinpoint;
    private int initialXPodTicks;
    private int initialYPodTicks;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private AprilTagClusterDetection hiveDetection;
    private long launchCheckStartedNanos;

    MultipleTelemetry tel;

    protected BioBuzzAuto(Alliance alliance, StartPosition route, HiveSide hiveSide,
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

    protected boolean driveOnly() {
        return false;
    }

    @Override
    public void init() {
        state = State.READY;
        stateReason = "Waiting for START";
        launchResult = null;
        hiveDetection = null;
        FtcDashboard dashboard = FtcDashboard.getInstance();
        tel = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        tel.log().setCapacity(10);
        approachPath = buildApproachPath();
        parkingPath = buildParkingPath(launchPose);
        fieldView = new BioBuzzAutoFieldView(dashboard, approachPath, parkingPath);
        follower = BiobuzzConstants.create(hardwareMap);
        follower.setPose(startPose);
        if (driveOnly()) {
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
        if (!driveOnly()) {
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
        // Stop outputs before the 30-second AUTO ends, including if a stage runs late.
        if (autoTimer.seconds() >= AUTO_STOP_SECONDS) {
            if (state != State.COMPLETE && state != State.PATH_TIMED_OUT && state != State.AUTO_TIMED_OUT) {
                finish(State.AUTO_TIMED_OUT, "29.5 s Auto cutoff");
            }
            reportTelemetry();
            return;
        }

        follower.update();
        updateHiveDetection();

        switch (state) {
            case APPROACH:
                if (!follower.isBusy()) {
                    if (driveOnly()) {
                        parkFromCurrentPose("Approach complete, turning toward Park");
                    } else if (visionPortal == null
                            || visionPortal.getCameraState() == VisionPortal.CameraState.ERROR) {
                        finishLaunch("Webcam unavailable, launch skipped");
                    } else {
                        stopDrive();
                        launchCheckStartedNanos = System.nanoTime();
                        hiveDetection = null;
                        mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY);
                        enter(State.WAITING_TO_LAUNCH, "Waiting for upright Hive and flywheel speed");
                    }
                } else if (stateTimer.seconds() >= APPROACH_TIMEOUT_SECONDS) {
                    if (driveOnly()) {
                        finish(State.PATH_TIMED_OUT, "Approach timed out before parking");
                    } else {
                        finishLaunch("Approach timed out, launch skipped");
                    }
                }
                break;

            case WAITING_TO_LAUNCH:
                double speedError = Math.abs(BioBuzzMechanisms.LAUNCH_VELOCITY
                        - mechanisms.getFlywheelVelocity());
                if (stateTimer.seconds() >= LAUNCH_READY_TIMEOUT_SECONDS) {
                    finishLaunch(hiveIsUp() ? "Flywheel timed out, launch skipped"
                            : "Upright Hive not confirmed, launch skipped");
                } else if (hiveIsUp() && speedError <= FLYWHEEL_TOLERANCE) {
                    mechanisms.startFeedingLauncher();
                    enter(State.FEEDING, "Upright Hive confirmed and flywheel ready");
                }
                break;

            case FEEDING:
                if (stateTimer.seconds() >= FEED_SECONDS) {
                    finishLaunch("Feed timer complete");
                } else if (!hiveIsUp()) {
                    finishLaunch("Upright Hive no longer confirmed, feeding stopped");
                }
                break;

            case TURNING_TO_PARK:
                double headingError = Angle.normalizeSigned(parkingPath.heading(0.0) - follower.pose().heading());
                if (Math.abs(headingError) <= TURN_TOLERANCE_RADIANS) {
                    follower.follow(parkingPath);
                    enter(State.PARKING, "Turn complete, driving to Park");
                } else if (stateTimer.seconds() >= TURN_TIMEOUT_SECONDS) {
                    finish(State.PATH_TIMED_OUT, "Turn toward Park timed out");
                }
                break;

            case PARKING:
                if (!follower.isBusy()) {
                    finish(State.COMPLETE, "Parking path complete");
                } else if (stateTimer.seconds() >= PARKING_TIMEOUT_SECONDS) {
                    finish(State.PATH_TIMED_OUT, "Parking path timed out");
                }
                break;

            case READY:
            case COMPLETE:
            case PATH_TIMED_OUT:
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
        return hiveDetection != null && Math.abs(hiveDetection.ftcPose.roll) < 90.0;
    }

    private void enter(State nextState, String reason) {
        Pose pose = follower.pose();
        tel.log().add("%.1fs %s -> %s (%.1fs): %s @ %.1f, %.1f, %.0f deg",
                autoTimer.seconds(), state, nextState, state == State.READY ? 0 : stateTimer.seconds(),
                reason, pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        state = nextState;
        stateReason = reason;
        stateTimer.reset();
    }

    private void parkFromCurrentPose(String reason) {
        Pose currentPose = follower.pose();
        if (currentPose.distance(parkPose) == 0) {
            finish(State.COMPLETE, "Already at park");
            return;
        }

        stopDrive();
        stopLauncher();
        parkingPath = buildParkingPath(currentPose);
        fieldView.setRoute(approachPath, parkingPath);
        follower.hold(currentPose.withHeading(parkingPath.heading(0.0)));
        enter(State.TURNING_TO_PARK, reason);
    }

    private void finishLaunch(String reason) {
        launchResult = reason;
        parkFromCurrentPose(reason);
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
        tel.addData("Alliance", alliance);
        tel.addData("Start relative to parking", route);
        tel.addData("Hive target", hiveClusterName);
        tel.addData("State", state);
        tel.addData(driveOnly() ? "Drive test status" : "Auto status", stateReason);
        tel.addData("Follower", "%s (busy: %b)", follower.mode(), follower.isBusy());
        if (state.durationLimit > 0) {
            tel.addData("Stage time (s)", "%.1f / %.1f", stateTimer.seconds(), state.durationLimit);
        }
        if (follower.following()) {
            tel.addData("Path progress", "%.0f%%, segment %d",
                    follower.completion() * 100, follower.pathIndex() + 1);
        }
        if (state == State.TURNING_TO_PARK) {
            tel.addData("Turn target (deg)", "%.0f", Math.toDegrees(parkingPath.heading(0.0)));
        }
        tel.addData("Launch target (in, deg)", "%.1f, %.1f, %.0f",
                launchPose.x(), launchPose.y(), Math.toDegrees(launchPose.heading()));
        tel.addData("Park target (in)", "%.1f, %.1f", parkPose.x(), parkPose.y());
        double elapsed = state == State.READY ? 0 : autoTimer.seconds();
        tel.addData("AUTO seconds remaining", "%.1f", Math.max(0, 30.0 - elapsed));
        if (!driveOnly()) {
            tel.addData("Hive camera", visionPortal == null ? "Webcam unavailable" : visionPortal.getCameraState());
            tel.addData("Hive upright", hiveIsUp());
            if (hiveDetection != null) {
                tel.addData("Hive roll (deg)", "%.1f", hiveDetection.ftcPose.roll);
            }
            if (launchResult != null) {
                tel.addData("Launch result", launchResult);
            }
        }
        Pose pose = follower.pose();
        tel.addData("X (in)", pose.x());
        tel.addData("Y (in)", pose.y());
        tel.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        if (driveOnly()) {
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
            tel.addData("Flywheel speed error (ticks/s)", "%.0f",
                    Math.abs(BioBuzzMechanisms.LAUNCH_VELOCITY - flywheelVelocity));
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
