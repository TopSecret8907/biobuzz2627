package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Collections;
import java.util.Map;

public abstract class BioBuzzAuto extends OpMode {
    // Stage budgets total 27 seconds, leaving time before AUTO ends at 30 seconds.
    private static final double APPROACH_TIMEOUT_SECONDS = 4.0;
    private static final double DRIVE_TEST_DEVIATION_LIMIT_INCHES = 2.0;
    private static final double DRIVE_TEST_APPROACH_DEVIATION_LIMIT_INCHES = 4.0;
    private static final double PARK_MIN_APPROACH_TRAVEL_INCHES = 10.0;
    private static final double PARKING_TIMEOUT_SECONDS = 14.0;
    private static final double AUTO_STOP_SECONDS = 29.5;
    private static final double SPINUP_TIMEOUT_SECONDS = 5.0;
    private static final double FLYWHEEL_TOLERANCE = 75;

    // Timed feed for four preloads. Tune on the robot with a full load.
    private static final double FEED_SECONDS = 4.0;
    protected enum StartPosition { FAR, NEAR }

    private enum State {
        READY(0), APPROACH(APPROACH_TIMEOUT_SECONDS), SPINUP(SPINUP_TIMEOUT_SECONDS),
        FEEDING(FEED_SECONDS), PARKING(PARKING_TIMEOUT_SECONDS),
        COMPLETE(0), PATH_ABORTED(0), PATH_TIMED_OUT(0), AUTO_TIMED_OUT(0);

        final double durationLimit;

        State(double durationLimit) {
            this.durationLimit = durationLimit;
        }
    }

    private final ElapsedTime autoTimer = new ElapsedTime();
    private final ElapsedTime stateTimer = new ElapsedTime();
    private final StartPosition route;
    private final Pose startPose;
    private final Pose launchPose;
    private final Pose parkPose;
    private State state = State.READY;
    private String stateReason;
    private double peakApproachForwardCommand;
    private double peakParkingStrafeCommand;
    private boolean spinupTimedOut;
    private Follower follower;
    private BioBuzzMechanisms mechanisms;
    private Path approachPath;
    private Path parkingPath;
    private BioBuzzAutoFieldView fieldView;
    private GoBildaPinpointDriver driveTestPinpoint;
    private int initialXPodTicks;
    private int initialYPodTicks;

    MultipleTelemetry tel;



    protected BioBuzzAuto(StartPosition route, Pose startPose,
                         Pose launchPose, Pose parkPose) {
        this.route = route;
        this.startPose = startPose;
        this.launchPose = launchPose;
        this.parkPose = parkPose;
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
        peakApproachForwardCommand = 0.0;
        peakParkingStrafeCommand = 0.0;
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
        fieldView.show(startPose);
        reportTelemetry(false);
    }

    @Override
    public void init_loop() {
        follower.update();
        reportTelemetry(false);
    }

    @Override
    public void start() {
        autoTimer.reset();
        spinupTimedOut = false;
        follower.setPose(startPose);
        follower.follow(approachPath);
        enter(State.APPROACH, "Start pressed");
    }

    @Override
    public void loop() {
        // Stop outputs before the 30-second AUTO ends, including if a stage runs late.
        if (autoTimer.seconds() >= AUTO_STOP_SECONDS) {
            if (state != State.COMPLETE && state != State.PATH_ABORTED
                    && state != State.PATH_TIMED_OUT && state != State.AUTO_TIMED_OUT) {
                finish(State.AUTO_TIMED_OUT, "29.5 s Auto cutoff");
            }
            reportTelemetry(false);
            return;
        }

        State updatedStage = state;
        follower.update();

        switch (state) {
            case APPROACH:
                if (driveOnly()) {
                    updateDriveTestApproach();
                } else if (!follower.isBusy()) {
                    stopDrive();
                    mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY);
                    enter(State.SPINUP, "Approach complete");
                } else if (stateTimer.seconds() >= APPROACH_TIMEOUT_SECONDS) {
                    parkFromCurrentPose("Approach timed out, launch skipped");
                }
                break;

            case SPINUP:
                double speedError = Math.abs(BioBuzzMechanisms.LAUNCH_VELOCITY
                        - mechanisms.getFlywheelVelocity());
                if (speedError <= FLYWHEEL_TOLERANCE) {
                    mechanisms.startFeedingLauncher();
                    enter(State.FEEDING, "Flywheel within tolerance");
                } else if (stateTimer.seconds() >= SPINUP_TIMEOUT_SECONDS) {
                    spinupTimedOut = true;
                    startParking("Flywheel timed out, feeding skipped");
                }
                break;

            case FEEDING:
                if (stateTimer.seconds() >= FEED_SECONDS) {
                    startParking("Feed timer complete");
                }
                break;

            case PARKING:
                if (driveOnly() && distanceFromPath(parkingPath, follower.pose()) > DRIVE_TEST_DEVIATION_LIMIT_INCHES) {
                    finish(State.PATH_ABORTED, "Odometry pose left the parking path");
                } else if (!follower.isBusy()) {
                    finish(State.COMPLETE, "Parking path complete");
                } else if (stateTimer.seconds() >= PARKING_TIMEOUT_SECONDS) {
                    finish(State.PATH_TIMED_OUT, "Parking path timed out");
                }
                break;

            case READY:
            case COMPLETE:
            case PATH_ABORTED:
            case PATH_TIMED_OUT:
            case AUTO_TIMED_OUT:
                break;
        }

        reportTelemetry(state == updatedStage);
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

    private void updateDriveTestApproach() {
        Pose pose = follower.pose();
        double closest = approachPath.curve.closestParameter(pose.toVector2D());
        double travel = approachPath.curve.length() - approachPath.curve.remainingDistance(closest);
        double deviation = pose.distance(approachPath.get(closest));
        double deviationLimit = closest == 0.0 ? DRIVE_TEST_DEVIATION_LIMIT_INCHES
                : DRIVE_TEST_APPROACH_DEVIATION_LIMIT_INCHES;

        if (deviation > deviationLimit) {
            finish(State.PATH_ABORTED, "Odometry pose left the approach path");
        } else if (travel >= PARK_MIN_APPROACH_TRAVEL_INCHES) {
            parkFromCurrentPose("Cleared top wall, parking");
        } else if (!follower.isBusy()) {
            finish(State.PATH_ABORTED, "Approach ended before clearing the top wall");
        } else if (stateTimer.seconds() >= APPROACH_TIMEOUT_SECONDS) {
            finish(State.PATH_TIMED_OUT, "Approach timed out before parking");
        }
    }

    private void parkFromCurrentPose(String reason) {
        Pose currentPose = follower.pose();
        if (currentPose.distance(parkPose) == 0) {
            finish(State.COMPLETE, "Already at park");
            return;
        }

        stopDrive();
        parkingPath = buildParkingPath(currentPose);
        fieldView.setRoute(approachPath, parkingPath);
        startParking(reason);
    }

    private void startParking(String reason) {
        stopLauncher();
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

    private double distanceFromPath(Path path, Pose pose) {
        double closest = path.curve.closestParameter(pose.toVector2D());
        return pose.distance(path.get(closest));
    }

    private void reportTelemetry(boolean updatedCurrentStage) {
        tel.addData("Start relative to parking", route);
        tel.addData("State", state);
        tel.addData("Follower", "%s (busy: %b)", follower.mode(), follower.isBusy());
        if (state.durationLimit > 0) {
            tel.addData("Stage time (s)", "%.1f / %.1f", stateTimer.seconds(), state.durationLimit);
        }
        if (follower.following()) {
            tel.addData("Path progress", "%.0f%%, segment %d",
                    follower.completion() * 100, follower.pathIndex() + 1);
        }
        tel.addData("Launch target (in, deg)", "%.1f, %.1f, %.0f",
                launchPose.x(), launchPose.y(), Math.toDegrees(launchPose.heading()));
        tel.addData("Park target (in)", "%.1f, %.1f", parkPose.x(), parkPose.y());
        double elapsed = state == State.READY ? 0 : autoTimer.seconds();
        tel.addData("AUTO seconds remaining", "%.1f", Math.max(0, 30.0 - elapsed));
        if (spinupTimedOut) {
            tel.addLine("Flywheel speed timed out. Launch skipped.");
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
            tel.addData("Drive test status", stateReason);
            tel.addData("From Start X (in)", "%.2f", pose.x() - startPose.x());
            tel.addData("From Start Y (in)", "%.2f", pose.y() - startPose.y());
            tel.addData("Distance to Launch (in)", "%.2f", pose.distance(launchPose));
            tel.addData("Distance to Park (in)", "%.2f", pose.distance(parkPose));
            tel.addData("Distance off Approach (in)", "%.2f", distanceFromPath(approachPath, pose));
            tel.addData("Distance off Parking Path (in)", "%.2f", distanceFromPath(parkingPath, pose));
            Map<String, Object> commands = updatedCurrentStage && follower.following()
                    ? follower.drivetrain.debug() : Collections.emptyMap();
            double forwardCommand = ((Number) commands.getOrDefault("forward", 0.0)).doubleValue();
            double strafeCommand = ((Number) commands.getOrDefault("strafe", 0.0)).doubleValue();
            if (state == State.APPROACH) {
                peakApproachForwardCommand = Math.max(peakApproachForwardCommand, Math.abs(forwardCommand));
            } else if (state == State.PARKING) {
                peakParkingStrafeCommand = Math.max(peakParkingStrafeCommand, Math.abs(strafeCommand));
            }
            tel.addData("Forward command", forwardCommand);
            tel.addData("Strafe command", strafeCommand);
            tel.addData("Peak approach forward command", "%.3f", peakApproachForwardCommand);
            tel.addData("Peak parking strafe command", "%.3f", peakParkingStrafeCommand);
        }
        double flywheelVelocity = mechanisms.getFlywheelVelocity();
        tel.addData("Flywheel (ticks/s)", "%.0f", flywheelVelocity);
        if (state == State.SPINUP || state == State.FEEDING) {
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
    }
}
