package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.hardware.HardwareMap;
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

/** Uses the existing Auto's cluster filter, freshness limit, and upright roll range. */
final class BioBuzzHiveVision implements AutoCloseable {
    private static final long MAX_FRAME_AGE_NANOS = TimeUnit.MILLISECONDS.toNanos(250);
    private final String target;
    private VisionPortal portal;
    private AprilTagProcessor processor;
    private AprilTagClusterDetection detection;
    private long checkStartedNanos;

    BioBuzzHiveVision(HardwareMap hardwareMap, String target) {
        this.target = target;
        reset();
        try {
            WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
            if (webcam != null) {
                processor = new AprilTagProcessor.Builder()
                        .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                        .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                        .build();
                portal = new VisionPortal.Builder().setCamera(webcam).addProcessor(processor).build();
            }
        } catch (RuntimeException e) {
            RobotLog.ee("BioBuzzFlowerCycle", e, "Could not start the Hive webcam");
        }
    }

    void reset() {
        checkStartedNanos = System.nanoTime();
        detection = null;
    }

    void update() {
        if (portal == null || portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            detection = null;
            return;
        }
        List<AprilTagDetection> fresh = processor.getFreshDetections();
        if (fresh != null) {
            detection = null;
            for (AprilTagDetection tag : fresh) {
                if (tag instanceof AprilTagClusterDetection && tag.ftcPose != null
                        && tag.frameAcquisitionNanoTime >= checkStartedNanos) {
                    AprilTagClusterDetection cluster = (AprilTagClusterDetection) tag;
                    if (cluster.metadata != null && target.equals(cluster.metadata.name)) {
                        detection = cluster;
                        break;
                    }
                }
            }
        }
        if (detection != null
                && System.nanoTime() - detection.frameAcquisitionNanoTime > MAX_FRAME_AGE_NANOS) {
            detection = null;
        }
    }

    boolean hasDetection() {
        return detection != null;
    }

    boolean isUp() {
        return detection != null && detection.ftcPose.roll > -7 && detection.ftcPose.roll < -5;
    }

    boolean isUnavailable() {
        return portal == null || portal.getCameraState() == VisionPortal.CameraState.ERROR;
    }

    String getStatus() {
        return portal == null ? "Webcam unavailable" : portal.getCameraState().name();
    }

    @Override
    public void close() {
        if (portal != null) {
            portal.close();
            portal = null;
        }
    }
}
