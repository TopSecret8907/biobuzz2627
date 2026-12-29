package org.firstinspires.ftc.teamcode.pedro.EliPractice;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.BioBuzzHiveVision;
import org.firstinspires.ftc.teamcode.pedro.BioBuzzMechanisms;

@TeleOp
public class TurretTuning extends LinearOpMode {
    private static final String HIVE_TARGET = "RED SCORING";

    public DcMotorEx flywheelMotor;
    double D = 0.0;
    double P = 0.0;
    // values that get added or subtracted to D or P when we use the d-pad
    double[] stepSizes = {100.0, 10.0, 1.0, 0.1, 0.01};
    // this tells us which value in the list we are going to use next time the d-pad is pressed
    int stepIndex = 2;

    @Override
    public void runOpMode() {
        BioBuzzMechanisms mechanisms = new BioBuzzMechanisms(hardwareMap);
        try (BioBuzzHiveVision hive = new BioBuzzHiveVision(hardwareMap, HIVE_TARGET)) {
            runTeleOp(mechanisms, hive);
        }
    }

    public void runTeleOp(BioBuzzMechanisms mechanisms, BioBuzzHiveVision hive) {
        // motor setup
        flywheelMotor = hardwareMap.get(DcMotorEx.class, "turret");
        flywheelMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // direction is reverse on old flywheel, forward on new flywheel
        flywheelMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        // PIDF setup
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, D, 0);
        flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        // ftc dashboard telemetry setup
        MultipleTelemetry tel = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        waitForStart();
        while (opModeIsActive()) {
            // change value that gets added or subtracted from P or D when using the d-pad
            if (gamepad1.circleWasPressed()) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            // decrease D
            if (gamepad1.dpadLeftWasPressed()) {
                D -= stepSizes[stepIndex];
            }
            // increase D
            if (gamepad1.dpadRightWasPressed()) {
                D += stepSizes[stepIndex];
            }
            // decrease P
            if (gamepad1.dpadDownWasPressed()) {
                P -= stepSizes[stepIndex];
            }
            // increase P
            if (gamepad1.dpadUpWasPressed()) {
                P += stepSizes[stepIndex];
            }
            hive.update();
            if (hive.hasDetection()) {
                if (hive.getBearingDegrees() < 0) {
                  //  mechanisms.startRotatingTurret(0.3);
                    while (opModeIsActive() && hive.hasDetection()
                            && hive.getBearingDegrees() < 0) {
                        hive.update();
                    }
                   // mechanisms.stopRotatingTurret();
                } else if (hive.getBearingDegrees() != 0) {
                    //mechanisms.startRotatingTurret(-0.3);
                    while (opModeIsActive() && hive.hasDetection()
                            && hive.getBearingDegrees() > 0) {
                        hive.update();
                    }
                    //mechanisms.stopRotatingTurret();
                }
            }
            // set new PIDF coefficients
            pidfCoefficients = new PIDFCoefficients(P, 0, D, 0);
            flywheelMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

            // telemetry
            tel.addData("Tuning P", P);
            tel.addData("Tuning D", D);
            tel.addData("Step Size", stepSizes[stepIndex]);
            tel.addData("Bearing", hive.getBearingDegrees());
            tel.update();
        }
    }
}