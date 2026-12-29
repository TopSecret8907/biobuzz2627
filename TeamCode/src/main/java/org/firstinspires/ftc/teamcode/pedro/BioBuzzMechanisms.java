package org.firstinspires.ftc.teamcode.pedro;

import android.graphics.Color;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.I2cDevice;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

public final class BioBuzzMechanisms {
    public static final int LAUNCH_VELOCITY = 1200;
    private static final double LAUNCH_TRANSFER_POWER = 0.5;

    private final Servo gate;
    private final Servo flowerWedge;
    private final DcMotorEx flywheel1;
    private final DcMotor flywheel2;
    //private final DcMotorEx turret;
    private final DcMotor intake;
    private final DcMotorEx transfer;
    private final List<VoltageSensor> voltageSensors;
//    private final AnalogInput currentAmps;
//    private final NormalizedColorSensor colorSensor;

    public BioBuzzMechanisms(HardwareMap hardwareMap) {
        gate = hardwareMap.get(Servo.class, "gate");
        flowerWedge = hardwareMap.get(Servo.class, "flowerWedge");
        flywheel1 = hardwareMap.get(DcMotorEx.class, "flywheel1");
        flywheel2 = hardwareMap.get(DcMotorEx.class, "flywheel2");
        //turret = hardwareMap.get(DcMotorEx.class, "turret");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
//        colorSensor = hardwareMap.get(NormalizedColorSensor.class, "color");
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);
//
//        currentAmps = hardwareMap.get(AnalogInput.class, "current");
//        currentAmps = hardwareMap.get(AnalogInput.class, "voltage");
    }

    public void initialize() {
        setGateOpen(false);
        setFlowerWedgeLowered(false);
        flywheel1.setDirection(DcMotor.Direction.REVERSE);
        flywheel2.setDirection(DcMotor.Direction.FORWARD);
        //turret.setDirection(DcMotor.Direction.REVERSE);
        //turret.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheel1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
       flywheel2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        flywheel1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(200, 0, 0, 12.6));

    }

//    public void startRotatingTurret(double power) {
//        turret.setPower(power);
//    }
//
//    public void stopRotatingTurret() {
//        turret.setPower(0);
//    }

    public void configureForAutonomous() {
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void startFeedingLauncher() {
        setTransfer(DcMotor.Direction.FORWARD, LAUNCH_TRANSFER_POWER);
        setGateOpen(true);
    }

    public void stopFeedingLauncher() {
        setGateOpen(false);
        stopTransfer();
    }

    public void setIntake(DcMotor.Direction direction, double power) {
        intake.setDirection(direction);
        intake.setPower(power);
    }

    public void stopIntake() {
        intake.setPower(0);
    }

    public void setTransfer(DcMotor.Direction direction, double power) {
        transfer.setDirection(direction);
        transfer.setPower(power);
    }

    public void stopTransfer() {
        transfer.setPower(0);
    }

    public void setGateOpen(boolean open) {
        gate.setPosition(open ? 0.035 : 0);
    }

    public void setFlowerWedgeLowered(boolean lowered) {
        flowerWedge.setPosition(lowered ? 0.50 : 0);
    }

    public void setFlywheelVelocity(double ticksPerSecond) {
        flywheel1.setVelocity(ticksPerSecond);
    }

    public void stopFlywheel() {
        flywheel1.setPower(0);
    }

    public double getFlywheelVelocity() {
        return flywheel1.getVelocity();
    }

    public double getFlywheelPower() {
        return flywheel1.getPower();
    }

//    public double getCurrentVoltage() {
//        double lowestVoltage = Double.POSITIVE_INFINITY;
//        for (VoltageSensor sensor : voltageSensors) {
//            double voltage = sensor.getVoltage();
//            // The SDK can return zero when a hub fails to respond.
//            if (!Double.isFinite(voltage) || voltage <= 0) {
//                return Double.NaN;
//            }
//            lowestVoltage = Math.min(lowestVoltage, voltage);
//        }
//        return Double.isFinite(lowestVoltage) ? lowestVoltage : Double.NaN;
//    }

//    public double getCurrentCurrent() {return currentAmps.getVoltage()*(80/3.3);}

    public double getIntakePower() {return intake.getPower();}

    public double getTransferPower() {return transfer.getPower();}

    public double getTransferVelocity() {return transfer.getVelocity();}

    //public double getTurretPosition() {return turret.getCurrentPosition();}

//    public float getColor() {
//        NormalizedRGBA rgba = colorSensor.getNormalizedColors();
//        float[] hsv = new float[3];
//        Color.RGBToHSV((int)(rgba.red * 255), (int)(rgba.green * 255), (int)(rgba.blue * 255), hsv);
//        return hsv[0];
//    }
}
