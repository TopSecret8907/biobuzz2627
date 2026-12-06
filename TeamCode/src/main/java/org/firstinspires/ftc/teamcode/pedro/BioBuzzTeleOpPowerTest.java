package org.firstinspires.ftc.teamcode.pedro;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.AnalogSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.VoltageSensor;


@TeleOp
public class BioBuzzTeleOpPowerTest extends LinearOpMode {
    private static final int FLYWHEEL_STAGE_MS = 4000;
    private static final double INITIAL_VELOCITY_FRACTION = 0.5;
    private static final double INTERMEDIATE_VELOCITY_FRACTION = 0.8;
    private static boolean flywheelStatus = false;
    MultipleTelemetry tel;

    @Override
    public void runOpMode() {
        BioBuzzMechanisms mechanisms = new BioBuzzMechanisms(hardwareMap);
        MecanumDrive drive = new MecanumDrive(hardwareMap);
        FtcDashboard dashboard = FtcDashboard.getInstance();
        tel = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        tel.log().setCapacity(30);
//        DigitalChannel dc1 = hardwareMap.get(DigitalChannel.class, "dc1");
//        DigitalChannel dc2 = hardwareMap.get(DigitalChannel.class, "dc2");
//        DigitalChannel dc3 = hardwareMap.get(DigitalChannel.class, "dc3");
//        DigitalChannel dc4 = hardwareMap.get(DigitalChannel.class, "dc4");
//        dc1.setMode(DigitalChannel.Mode.INPUT);
//        dc2.setMode(DigitalChannel.Mode.INPUT);
//        dc3.setMode(DigitalChannel.Mode.INPUT);
//        dc4.setMode(DigitalChannel.Mode.INPUT);

        // The original ramp counts time spent waiting for Start.
        mechanisms.initialize();

        waitForStart();

        if (opModeIsActive()) {
            mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY * INITIAL_VELOCITY_FRACTION);
            while (opModeIsActive()) {
                drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_bumper);
                updateMechanismControls(mechanisms);
                updateMechanismControls2(mechanisms);
//                List<Boolean> dcList = List.of(dc1.getState(), dc2.getState(), dc3.getState(), dc4.getState());
//                updateTelemetry(mechanisms, dcList);
                updateTelemetry(mechanisms);
            }
        }
    }
    private void updateMechanismControls2(BioBuzzMechanisms mechanisms) {
        if (gamepad2.leftTriggerWasPressed()) {
            mechanisms.setIntake(DcMotor.Direction.REVERSE, 1);
        }
        if (gamepad2.leftTriggerWasReleased()) {
            mechanisms.stopIntake();
        }
        if (gamepad2.leftBumperWasPressed()) {
            mechanisms.setTransfer(DcMotor.Direction.FORWARD, 1);
        }
        if (gamepad2.leftBumperWasReleased()) {
            mechanisms.stopTransfer();
        }
        if (gamepad2.dpadUpWasPressed()) {
            mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY * INITIAL_VELOCITY_FRACTION);
        }
        if (gamepad2.dpadDownWasPressed()) {
            mechanisms.stopFlywheel();
        }
        if (gamepad2.rightTriggerWasPressed()) {
            mechanisms.setIntake(DcMotor.Direction.FORWARD, 0.5);
        }
        if (gamepad2.rightTriggerWasReleased()) {
            mechanisms.stopIntake();
        }
        if (gamepad2.rightBumperWasPressed()) {
            mechanisms.setTransfer(DcMotor.Direction.FORWARD, 0.5);
        }
        if (gamepad2.rightBumperWasReleased()) {
            mechanisms.stopTransfer();
        }
        if (gamepad1.circleWasPressed()) {
            mechanisms.setTransfer(DcMotor.Direction.REVERSE, 0.5);
        }
        if (gamepad1.circleWasReleased()) {
            mechanisms.stopTransfer();
        }
    }
    private void updateMechanismControls(BioBuzzMechanisms mechanisms) {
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
        tel.addData("Current Current", mechanisms.getCurrentCurrent());
        tel.addData("Current Voltage", mechanisms.getCurrentVoltage());
        tel.addData("flywheelVelocity", mechanisms.getFlywheelVelocity());
        tel.addData("flywheelPower", mechanisms.getFlywheelPower());
        tel.addData("intakePower", mechanisms.getIntakePower());
        tel.addData("transferPower", mechanisms.getTransferPower());
        tel.addData("transferVelocity", mechanisms.getTransferVelocity());
//        countPollen(list);
        tel.update();
    }
}
