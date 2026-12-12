package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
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

@TeleOp
public class BioBuzzTeleOp extends LinearOpMode {
    private static final int FLYWHEEL_STAGE_MS = 4000;
    private static final double INITIAL_VELOCITY_FRACTION = 0.5;
    private static final double INTERMEDIATE_VELOCITY_FRACTION = 0.8;
    private static final String WEBCAM_NAME = "Webcam 1";
    private static final long MAX_HIVE_FRAME_AGE_NANOS = TimeUnit.MILLISECONDS.toNanos(250);
    private static final double BEARING_ERROR = 0;
    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTag;
    private AprilTagClusterDetection hiveDetection;
    private long launchCheckStartedNanos;
    private final String hiveClusterName = "RED AUDIENCE";
    private GoBildaPinpointDriver driveTestPinpoint;
    private Follower follower;


    @Override
    public void runOpMode() {
        BioBuzzMechanisms mechanisms = new BioBuzzMechanisms(hardwareMap);
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        initHiveVision();
//        DigitalChannel dc1 = hardwareMap.get(DigitalChannel.class, "dc1");
//        DigitalChannel dc2 = hardwareMap.get(DigitalChannel.class, "dc2");
//        DigitalChannel dc3 = hardwareMap.get(DigitalChannel.class, "dc3");
//        DigitalChannel dc4 = hardwareMap.get(DigitalChannel.class, "dc4");
//        dc1.setMode(DigitalChannel.Mode.INPUT);
//        dc2.setMode(DigitalChannel.Mode.INPUT);
//        dc3.setMode(DigitalChannel.Mode.INPUT);
//        dc4.setMode(DigitalChannel.Mode.INPUT);

        // The original ramp counts time spent waiting for Start.
        ElapsedTime flywheelTimer = new ElapsedTime();
        flywheelTimer.reset();
        mechanisms.initialize();
        follower = BiobuzzConstants.create(hardwareMap);
        follower.setPose(Pose.zero());

        waitForStart();

        if (opModeIsActive()) {
            mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY * INITIAL_VELOCITY_FRACTION);
            boolean flywheelAtTargetStage = false;
            while (opModeIsActive()) {
                drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_bumper);
                updateMechanismControls(mechanisms, drive);

                if (!flywheelAtTargetStage) {
                    if (flywheelTimer.milliseconds() >= FLYWHEEL_STAGE_MS * 2) {
                        mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY);
                        flywheelAtTargetStage = true;
                    }
                    if (flywheelTimer.milliseconds() >= FLYWHEEL_STAGE_MS
                            && flywheelTimer.milliseconds() < FLYWHEEL_STAGE_MS * 2) {
                        mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY * INTERMEDIATE_VELOCITY_FRACTION);
                    }
                }

//                List<Boolean> dcList = List.of(dc1.getState(), dc2.getState(), dc3.getState(), dc4.getState());
//                updateTelemetry(mechanisms, dcList);
                updateTelemetry(mechanisms);
            }
        }
    }

    private void updateMechanismControls(BioBuzzMechanisms mechanisms, MecanumDrive drive) {
        // Preserve the write order when controls share a motor in the same loop.
        if (gamepad1.rightTriggerWasPressed()) {
            mechanisms.setIntake(DcMotor.Direction.REVERSE, 1);
            mechanisms.setTransfer(DcMotor.Direction.FORWARD, 1);
        }
        if (gamepad1.rightTriggerWasReleased()) {
            mechanisms.stopIntake();
            mechanisms.stopTransfer();
        }
        if (gamepad1.dpadUpWasPressed()) {
            mechanisms.setIntake(DcMotor.Direction.FORWARD, 0.5);
        }
        if (gamepad1.dpadUpWasReleased()) {
            mechanisms.stopIntake();
        }
        if (gamepad1.leftTriggerWasPressed()) {
            mechanisms.startFeedingLauncher();
        }
        if (gamepad1.leftTriggerWasReleased()) {
            mechanisms.stopFeedingLauncher();
        }
        if (gamepad1.squareWasPressed()) {
            mechanisms.setTransfer(DcMotor.Direction.REVERSE, 0.5);
        }
        if (gamepad1.squareWasReleased()) {
            mechanisms.stopTransfer();
        }
        if (gamepad1.circleWasPressed()) {
            mechanisms.setFlowerWedgeLowered(true);
        }
        if (gamepad1.triangleWasPressed()) {
            mechanisms.setFlowerWedgeLowered(false);
        }

        if (gamepad1.leftBumperWasPressed()) {
            while (gamepad1.left_bumper) {
                updateHiveDetection();
                if (hiveDetection != null) {
                    if (hiveDetection.ftcPose.bearing < 0) {
                        drive.drive(0, 0, 0.3, false);
                        while (hiveDetection != null && hiveDetection.ftcPose.bearing < -BEARING_ERROR && opModeIsActive()) {
                            updateHiveDetection();
                        }
                        drive.drive(0, 0, 0, false);
                    } else if (hiveDetection.ftcPose.bearing != 0) {
                        drive.drive(0, 0, -0.3, false);
                        while (hiveDetection != null && hiveDetection.ftcPose.bearing > BEARING_ERROR && opModeIsActive()) {
                            updateHiveDetection();
                        }
                        drive.drive(0, 0, 0, false);
                    }
                }
            }
        }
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

//    private void countPollen(List<Boolean> pollenList) {
//        int pollenCount = 0;
//        for (boolean pollen : pollenList) {
//            if (pollen) {
//                pollenCount += 1;
//            }
//        }
//        telemetry.addData("Pollen Count", pollenCount);
//    }

//    private void updateTelemetry(BioBuzzMechanisms mechanisms, List<Boolean> list) {
    private void updateTelemetry(BioBuzzMechanisms mechanisms) {
        Pose pose = follower.pose();
        telemetry.addLine("Pinpoint");
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));
        telemetry.addLine("Motors");
        telemetry.addData("flywheelVelocity", mechanisms.getFlywheelVelocity());
        telemetry.addData("targetVelocity", BioBuzzMechanisms.LAUNCH_VELOCITY);
        telemetry.addData("flywheelPower", mechanisms.getFlywheelPower());
//        countPollen(list);
        telemetry.update();
    }
}
// pregnant man emoji --> 🫃