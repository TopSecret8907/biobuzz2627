package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathSegment;
import com.qualcomm.robotcore.util.ElapsedTime;

final class BioBuzzAutoFieldView {
    private static final double FIELD_SIZE = BioBuzzAutoNoMoose.FIELD_SIZE_INCHES;
    private static final double ROBOT_MARKER_RADIUS = 4.5;
    private static final double UPDATE_INTERVAL_MS = 100.0;
    private static final int SAMPLES_PER_SEGMENT = 24;

    private final FtcDashboard dashboard;
    private final Canvas routeOverlay = new Canvas();
    private final ElapsedTime updateTimer = new ElapsedTime();

    BioBuzzAutoFieldView(FtcDashboard dashboard, Path approachPath, Path parkingPath, Pose parkingControlPoint) {
        this.dashboard = dashboard;
        setRoute(approachPath, parkingPath, parkingControlPoint);
    }

    void setRoute(Path approachPath, Path parkingPath, Pose parkingControlPoint) {
        routeOverlay.clear();
        // Dashboard rotates its centered drawing frame 90 degrees relative to the field image.
        // In that frame, (-72, 72) is the image's lower-left corner. Match Pedro's axes there.
        routeOverlay.setTranslation(-FIELD_SIZE / 2, FIELD_SIZE / 2)
                .setRotation(-Math.PI / 2)
                .setStrokeWidth(1);
        drawPath(routeOverlay.setStroke("#56e4db"), approachPath);
        drawPath(routeOverlay.setStroke("#ffc55c"), parkingPath);
        routeOverlay.setFill("#ffffff");
        drawMarker(routeOverlay, approachPath.get(0), "Start", 3);
        drawMarker(routeOverlay, approachPath.endPose(), "Launch", -6);
        drawMarker(routeOverlay, parkingPath.endPose(), "Park", 3);
        if (parkingControlPoint != null) {
            drawMarker(routeOverlay, parkingControlPoint, "Control", 6);
        }
    }

    void update(Pose robotPose) {
        if (updateTimer.milliseconds() >= UPDATE_INTERVAL_MS) {
            show(robotPose);
        }
    }

    void show(Pose robotPose) {
        TelemetryPacket packet = new TelemetryPacket(false);
        packet.field().drawImage("/images/biobuzz-field.webp", 0, 0, FIELD_SIZE, FIELD_SIZE);

        Canvas overlay = packet.fieldOverlay();
        overlay.getOperations().addAll(routeOverlay.getOperations());

        double x = robotPose.x();
        double y = robotPose.y();
        overlay.setStroke("#ffffff")
                .strokeCircle(x, y, ROBOT_MARKER_RADIUS)
                .strokeLine(x, y,
                        x + ROBOT_MARKER_RADIUS * Math.cos(robotPose.heading()),
                        y + ROBOT_MARKER_RADIUS * Math.sin(robotPose.heading()));
        dashboard.sendTelemetryPacket(packet);
        updateTimer.reset();
    }

    private static void drawPath(Canvas overlay, Path path) {
        for (PathSegment segment : path.getSegments()) {
            double[] x = new double[SAMPLES_PER_SEGMENT + 1];
            double[] y = new double[SAMPLES_PER_SEGMENT + 1];
            for (int i = 0; i <= SAMPLES_PER_SEGMENT; i++) {
                Pose pose = segment.get((double) i / SAMPLES_PER_SEGMENT);
                x[i] = pose.x();
                y[i] = pose.y();
            }
            overlay.strokePolyline(x, y);
        }
    }

    private static void drawMarker(Canvas overlay, Pose pose, String label, double yOffset) {
        double labelX = Math.min(pose.x() + 3, FIELD_SIZE - 18);
        overlay.fillCircle(pose.x(), pose.y(), 1.75)
                .fillText(label, labelX, pose.y() + yOffset, "5px sans-serif", 0, false);
    }
}
