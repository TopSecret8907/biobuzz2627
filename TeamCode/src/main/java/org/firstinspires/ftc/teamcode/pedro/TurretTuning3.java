package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

@TeleOp
public class TurretTuning3 extends OpMode {
    private final TurretTuning2 turret = new TurretTuning2();
    private BioBuzzHiveVision hive = null;

    double[] stepSizes = {0.1, 0.01, 0.001, 0.0001, 0.00001};
    int stepIndex = 3;
    @Override
    public void init() {
        turret.init(hardwareMap);
        hive = new BioBuzzHiveVision(hardwareMap, "RED AUDIENCE");
        telemetry.addLine("Initialized all mechanisms");
    }

    @Override
    public void start() {
        turret.resetTimer();
    }

    @Override
    public void loop() {
        // vision logic
        hive.update();
        AprilTagClusterDetection detection = hive.ClusterDetection();

        turret.update(detection);

        if (gamepad1.circleWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            turret.setkP(turret.getkP() - stepSizes[stepIndex]);
        }
        if (gamepad1.dpadRightWasPressed()) {
            turret.setkP(turret.getkP() + stepSizes[stepIndex]);
        }

        if (gamepad1.dpadDownWasPressed()) {
            turret.setkD(turret.getkD() - stepSizes[stepIndex]);
        }
        if (gamepad1.dpadUpWasPressed()) {
            turret.setkD(turret.getkD() + stepSizes[stepIndex]);
        }

        if (hive.hasDetection()) {
            telemetry.addData("Cluster Name", detection.metadata.name);
        } else {
            telemetry.addLine("No Tag Detected. Stopping Turret Motor");
        }

        telemetry.addData("status", hive.getStatus());
        telemetry.addData("unavailable", hive.isUnavailable());
        telemetry.addData("hasDetection", hive.hasDetection());
        telemetry.addData("Tuning P", "%.5f (D-Pad L/R)", turret.getkP());
        telemetry.addData("Tuning D", "%.5f (D-Pad U/D)", turret.getkD());
        telemetry.addData("Step Size", "%.5f (Circle Button)", stepSizes[stepIndex]);

    }
}
