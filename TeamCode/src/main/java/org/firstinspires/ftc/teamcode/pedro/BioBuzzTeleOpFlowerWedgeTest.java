package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp
public class BioBuzzTeleOpFlowerWedgeTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        BioBuzzMechanisms mechanisms = new BioBuzzMechanisms(hardwareMap);
        mechanisms.initialize();

        waitForStart();
        if (opModeIsActive()) {
            while (opModeIsActive()) {
                updateMechanismControls(mechanisms);
            }
        }
    }
    private void updateMechanismControls(BioBuzzMechanisms mechanisms) {
        // Preserve the write order when controls share a motor in the same loop.
        if (gamepad1.rightTriggerWasPressed()) {
            mechanisms.setFlowerWedgeLowered(true);
        }
        if (gamepad1.leftTriggerWasPressed()) {
            mechanisms.setFlowerWedgeLowered(false);
        }

    }
}