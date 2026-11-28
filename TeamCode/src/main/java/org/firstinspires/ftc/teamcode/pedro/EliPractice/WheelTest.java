package org.firstinspires.ftc.teamcode.pedro.EliPractice;


import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.BioBuzzMechanisms;
import org.firstinspires.ftc.teamcode.pedro.MecanumDrive;

@TeleOp
public class WheelTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        BioBuzzMechanisms mechanisms = new BioBuzzMechanisms(hardwareMap);
        MecanumDrive drive = new MecanumDrive(hardwareMap);

        waitForStart();

        if (opModeIsActive()) {

            drive.drive(0   , 0.5, 0, false);
        }

    }

}

