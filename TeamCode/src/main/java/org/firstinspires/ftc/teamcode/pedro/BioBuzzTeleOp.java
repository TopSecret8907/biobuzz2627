//         _____   ____       _   _  ____ _______      _____  _____  ______  _____ _____
//        |  __ \ / __ \     | \ | |/ __ \__   __|    |  __ \|  __ \|  ____|/ ____/ ____|
//        | |  | | |  | |    |  \| | |  | | | |       | |__) | |__) | |__  | (___| (___
//        | |  | | |  | |    | . ` | |  | | | |       |  ___/|  _  /|  __|  \___ \\___ \
//        | |__| | |__| |    | |\  | |__| | | |       | |    | | \ \| |____ ____) |___) |
//        |_____/ \____/ ____|_|_\_|\____/  |_|__  _  |_| __ |_| _\_\______|_____/_____/
//        | |    |  ____|  ____|__   __|    |  _ \| |  | |  \/  |  __ \|  ____|  __ \
//        | |    | |__  | |__     | |       | |_) | |  | | \  / | |__) | |__  | |__) |
//        | |    |  __| |  __|    | |       |  _ <| |  | | |\/| |  ___/|  __| |  _  /
//        | |____| |____| |       | |       | |_) | |__| | |  | | |    | |____| | \ \
//        |______|______|_| ______|_|_____ _|____/_\____/|_|  |_|_|  __|______|_|  \_\
//        |_   _| \ | |    |__   __|  ____| |    |  ____|           / __ \|  __ \
//          | |  \| |       | |  | |__  | |    | |__     ______  | |  | | |__) |
//          | | . ` |       | |  |  __| | |    |  __|   |______| | |  | |  ___/
//         _| |_| |\  |       | |  | |____| |____| |____           | |__| | |
//        |_____|_|_\_|_     _|_|  |______|______|______|           \____/|_|___             _____ _    _
//        |_   _|__   __|    \ \        / /_   _| |    | |          / ____|  __ \     /\    / ____| |  | |
//          | |    | |        \ \  /\  / /  | | | |    | |         | |    | |__) |   /  \  | (___ | |__| |
//          | |    | |         \ \/  \/ /   | | | |    | |         | |    |  _  /   / /\ \  \___ \|  __  |
//         _| |_   | |          \  /\  /   _| |_| |____| |____     | |____| | \ \  / ____ \ ____) | |  | |
//        |_____|  |_|           \/  \/   |_____|______|______|     \_____|_|  \_\/_/    \_\_____/|_|  |_|
//                                  DO NOT PRESS
//                                  LEFT BUMPER
//                                  IN TELE-OP
//                                  IT WILL CRASH
package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp
public class BioBuzzTeleOp extends LinearOpMode {
    private static final int FLYWHEEL_STAGE_MS = 4000;
    private static final double INITIAL_VELOCITY_FRACTION = 0.5;
    private static final double INTERMEDIATE_VELOCITY_FRACTION = 0.8;
    private static final double LOW_VOLTAGE_VOLTS = 11.0;
    private static final double RECOVERED_VOLTAGE_VOLTS = 11.5;
    private static final double VOLTAGE_RECOVERY_MS = 500;
    private static final double VOLTAGE_SAMPLE_INTERVAL_MS = 40;
    private static final String HIVE_TARGET = "BLUE SCORING";
    private static final double BEARING_ERROR = 0;
    private GoBildaPinpointDriver driveTestPinpoint;
    private Follower follower;
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double nextVoltageSampleMs;
    private double voltageRecoveryStartedMs = Double.NaN;
    private double batteryVoltage = Double.NaN;
    private boolean voltageDriveLimited;
    public double bearingHeading = Math.PI;
    @Override
    public void runOpMode() {
        BioBuzzMechanisms mechanisms = new BioBuzzMechanisms(hardwareMap);
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        try (BioBuzzHiveVision hive = new BioBuzzHiveVision(hardwareMap, HIVE_TARGET)) {
            runTeleOp(mechanisms, drive, hive);
        }
    }

    private void runTeleOp(BioBuzzMechanisms mechanisms, MecanumDrive drive, BioBuzzHiveVision hive) {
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
        follower.setPose(new Pose(0, 0, 0));

        waitForStart();

        if (opModeIsActive()) {
//            mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY * INITIAL_VELOCITY_FRACTION);
//            boolean flywheelAtTargetStage = false;
            while (opModeIsActive()) {
                //updateVoltageDriveLimit(mechanisms);
                drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_bumper || voltageDriveLimited);
                updateMechanismControls(mechanisms, hive);

//                if (!flywheelAtTargetStage) {
//                    if (flywheelTimer.milliseconds() >= FLYWHEEL_STAGE_MS * 2) {
//                        mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY);
//                        flywheelAtTargetStage = true;
//                    }
//                    if (flywheelTimer.milliseconds() >= FLYWHEEL_STAGE_MS
//                            && flywheelTimer.milliseconds() < FLYWHEEL_STAGE_MS * 2) {
//                        mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY * INTERMEDIATE_VELOCITY_FRACTION);
//                    }
//                }

//                List<Boolean> dcList = List.of(dc1.getState(), dc2.getState(), dc3.getState(), dc4.getState());
//                updateTelemetry(mechanisms, dcList);
                updateTelemetry(mechanisms, hive);
            }
        }
    }

    private void updateVoltageDriveLimit(BioBuzzMechanisms mechanisms) {
        double nowMs = voltageTimer.milliseconds();
        if (nowMs < nextVoltageSampleMs) {
            return;
        }
//        batteryVoltage = mechanisms.getCurrentVoltage();
        nowMs = voltageTimer.milliseconds();
        nextVoltageSampleMs = nowMs + VOLTAGE_SAMPLE_INTERVAL_MS;

        if (Double.isNaN(batteryVoltage) || batteryVoltage < LOW_VOLTAGE_VOLTS) {
            voltageDriveLimited = true;
        }
        if (!voltageDriveLimited || !(batteryVoltage > RECOVERED_VOLTAGE_VOLTS)) {
            voltageRecoveryStartedMs = Double.NaN;
        } else if (Double.isNaN(voltageRecoveryStartedMs)) {
            voltageRecoveryStartedMs = nowMs;
        } else if (nowMs - voltageRecoveryStartedMs >= VOLTAGE_RECOVERY_MS) {
            voltageDriveLimited = false;
        }
    }

    private void updateMechanismControls(BioBuzzMechanisms mechanisms, BioBuzzHiveVision hive) {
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
            pointAtHive(hive);
//            pointAtHive(mechanisms, drive, hive);

        }
    }
//  if (april tag = upside-down) {point at april tag} else {ignore april tag}
//  if (abs(detection.ftcPose.roll) < 50.0) {point at april tag} else {ignore april tag}
    private void pointAtHive(BioBuzzHiveVision hive) {
        hive.update();
        if (hive.hasDetection()) {
            if (hive.getBearingDegrees() != 0) {
                bearingHeading = 0.1;
                if (hive.ClusterDetection() != null) {
                    bearingHeading = Math.toRadians(hive.getBearingDegrees());
                }
                move(new Pose(0.0, 0.0, 0.0),
                        new Pose(0.1, 0.1, bearingHeading), 15.0);
            }
        }
    }

//    private void pointAtHive(BioBuzzMechanisms mechanisms, MecanumDrive drive, BioBuzzHiveVision hive) {
//        while (opModeIsActive() && gamepad1.left_bumper) {
//            hive.update();
//            if (hive.hasDetection()) {
//                if (hive.getBearingDegrees() < 0) {
////                    drive.drive(0, 0, 0.3, false);
//                    //mechanisms.startRotatingTurret(0.3);
//                    while (opModeIsActive() && hive.hasDetection()
//                            && hive.getBearingDegrees() < -BEARING_ERROR) {
//                        hive.update();
//                    }
////                    drive.drive(0, 0, 0, false);
//                    //mechanisms.stopRotatingTurret();
//                } else if (hive.getBearingDegrees() != 0) {
////                    drive.drive(0, 0, -0.3, false);
//                    //mechanisms.startRotatingTurret(-0.3);
//                    while (opModeIsActive() && hive.hasDetection()
//                            && hive.getBearingDegrees() > BEARING_ERROR) {
//                        hive.update();
//                    }
//                }
//            }
//        }
//    }

    private void move(Pose startPose, Pose endPose, double speed) {
        follower.setPose(startPose);
        follower.follow(Paths.line(startPose, endPose).with(BiobuzzConstants
                .foresightConfig.maxVelocityConstraint.at(speed)));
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
    private void updateTelemetry(BioBuzzMechanisms mechanisms, BioBuzzHiveVision hive) {
        Pose pose = follower.pose();
        if (bearingHeading != Math.PI) {
            telemetry.addData("jendwkwefwks", bearingHeading);
        } else {
            telemetry.addData("jendwkwefwks", "hiewqijehbjfedhcfew");
        }
        telemetry.addLine("Pinpoint");
        telemetry.addData("X (in)", pose.x());
        telemetry.addData("Y (in)", pose.y());
        telemetry.addData("Heading (deg)", Math.toDegrees(pose.heading()));

        telemetry.addLine("Motors");
        telemetry.addData("flywheelVelocity", mechanisms.getFlywheelVelocity());
        telemetry.addData("targetVelocity", BioBuzzMechanisms.LAUNCH_VELOCITY);
        telemetry.addData("flywheelPower", mechanisms.getFlywheelPower());

        telemetry.addLine("Power");
        if (Double.isNaN(batteryVoltage)) {
            telemetry.addData("Hub voltage (V)", "Unavailable");
        } else {
            telemetry.addData("Hub voltage (V)", "%.2f", batteryVoltage);
        }
        telemetry.addData("Voltage drive limit", voltageDriveLimited ? "Active" : "Off");
        //telemetry.addData("Current :",mechanisms.getCurrentCurrent());
//        countPollen(list);
        telemetry.update();
    }
}
// pregnant man emoji --> 🫃
