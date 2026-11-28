package org.firstinspires.ftc.teamcode.pedro.other;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "LarryBoy Drive", group = "LarryBoy")
public class LarryTeleOp extends LinearOpMode {
    private static final double DPAD_DRIVE_POWER = 0.30;

    @Override
    public void runOpMode() {
        Mecanum drivetrain = new Mecanum(hardwareMap, LarryConstants.mecanumConfig);

        try {
            waitForStart();
            while (opModeIsActive()) {
                double leftStickX = gamepad1.left_stick_x;
                double leftStickY = gamepad1.left_stick_y;
                double rightStickX = gamepad1.right_stick_x;
                double forward = -leftStickY;
                double strafe = -leftStickX;

                int dpadForward = (gamepad1.dpad_up ? 1 : 0) - (gamepad1.dpad_down ? 1 : 0);
                int dpadStrafe = (gamepad1.dpad_left ? 1 : 0) - (gamepad1.dpad_right ? 1 : 0);
                int dpadAxes = Math.abs(dpadForward) + Math.abs(dpadStrafe);
                if (dpadAxes > 0) {
                    double power = DPAD_DRIVE_POWER / dpadAxes;
                    forward = dpadForward * power;
                    strafe = dpadStrafe * power;
                }

                drivetrain.drive(new DrivePowers(forward, strafe, -rightStickX), true);

                double[] wheelPowers = drivetrain.wheelPowers;
                telemetry.addData("Left stick X / Y", "%.2f  %.2f", leftStickX, leftStickY);
                telemetry.addData("Right stick X", "%.2f", rightStickX);
                telemetry.addData("Wheel commands (FL FR RL RR)", "%.2f  %.2f  %.2f  %.2f",
                        wheelPowers[0], wheelPowers[1], wheelPowers[2], wheelPowers[3]);
                telemetry.update();
            }
        } finally {
            drivetrain.stop(true);
        }
    }
}
