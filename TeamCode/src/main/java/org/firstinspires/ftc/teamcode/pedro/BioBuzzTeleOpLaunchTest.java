package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp
public class BioBuzzTeleOpLaunchTest extends LinearOpMode {
    private static final int FLYWHEEL_STAGE_MS = 4000;
    private static final double INITIAL_VELOCITY_FRACTION = 0.5;
    private static final double INTERMEDIATE_VELOCITY_FRACTION = 0.8;
    private static boolean flywheelStatus = true;
    private static boolean flywheelAtTargetStage;
    @Override
    public void runOpMode() {
        BioBuzzMechanisms mechanisms = new BioBuzzMechanisms(hardwareMap);
        MecanumDrive drive = new MecanumDrive(hardwareMap);

        // The original ramp counts time spent waiting for Start.
        ElapsedTime flywheelTimer = new ElapsedTime();
        flywheelTimer.reset();
        mechanisms.initialize();

        waitForStart();

        if (opModeIsActive()) {
            mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY * INITIAL_VELOCITY_FRACTION);
            flywheelAtTargetStage = false;
            while (opModeIsActive()) {
                drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                        gamepad1.right_bumper);
                updateMechanismControls(mechanisms);

                if (flywheelStatus) {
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
                }

                updateTelemetry(mechanisms);
            }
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
        if (gamepad1.leftBumperWasReleased()) {
            flywheelStatus = true;
            mechanisms.setFlywheelVelocity(BioBuzzMechanisms.LAUNCH_VELOCITY * INITIAL_VELOCITY_FRACTION);
            flywheelAtTargetStage = false;
        }
        if (gamepad1.rightBumperWasReleased()) {
            flywheelStatus = false;
            mechanisms.stopFlywheel();
        }
        if (gamepad1.leftTriggerWasPressed()) {
            mechanisms.startFeedingLauncher();
        }
        if (gamepad1.leftTriggerWasReleased()) {
            mechanisms.stopFeedingLauncher();
        }
    }

    private void updateTelemetry(BioBuzzMechanisms mechanisms) {
        telemetry.addLine("Motors");
        telemetry.addData("flywheelVelocity", mechanisms.getFlywheelVelocity());
        telemetry.addData("targetVelocity", BioBuzzMechanisms.LAUNCH_VELOCITY);
        telemetry.addData("flywheelPower", mechanisms.getFlywheelPower());
        telemetry.update();
    }
}
