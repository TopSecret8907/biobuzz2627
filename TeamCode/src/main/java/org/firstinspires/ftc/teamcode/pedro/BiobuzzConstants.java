package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class BiobuzzConstants {
    public static final MecanumConfig mecanumConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.backLeftName.set("backLeft");
        c.frontRightName.set("frontRight");
        c.backRightName.set("backRight");

        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static PinpointConfig pinpointConfig = new PinpointConfig(c -> {
        c.name.set("odometry");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-2.5615611038808748);
        c.yPodOffset.set(-4.572039626714751);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
//    public static PinpointConfig pinpointConfig = new PinpointConfig(c -> {
//        c.name.set("odometry");
//        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
//        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.xPodOffset.set(-90.1);
//        c.yPodOffset.set(143.95);
//        c.offsetUnits.set(DistanceUnit.MM);


//        c.xPodOffset.set(-1.9233093862458477);
//        c.yPodOffset.set(6.664016603484868);
//        c.globalDistanceUnit.set(DistanceUnit.INCH);
//        c.offsetUnits.set(DistanceUnit.INCH);


//        c.xPodOffset.set(-5.188086802565207);
//        c.yPodOffset.set(-3.9179028488519623);
//        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
//        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.globalDistanceUnit.set(DistanceUnit.INCH);
//        c.offsetUnits.set(DistanceUnit.INCH);
//    });

// http://192.168.43.1:10158/
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5139411201122086);
                Controller secondaryTranslationalForward = Controller.proportional(0.18988751112181185);
                Controller primaryTranslationalLateral = Controller.proportional(1.2510345304412005);
                Controller secondaryTranslationalLateral = Controller.proportional(0.4622238307397131);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01632759375118287));
                c.brake.set(Controller.proportionalFeedforward(0.01387845468850544));

                c.headingFeedback.set(Controller.proportional(9.13350924872978));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.050393310347460585, 0.006265302886410952));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10786112951392618, 0.05711558083285033));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012760174657428828, 0.0020150964451638143));

                c.maxAchievableForwardVelocity.set(62.44025936356542);
                c.maxAchievableStrafeVelocity.set(45.71524188005415);
                c.naturalForwardDeceleration.set(30.189201671395075);
                c.naturalStrafeDeceleration.set(69.22690077585398);
            }
    );
    public static Mecanum createDrivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, mecanumConfig);
    }

    public static Follower create(HardwareMap h) {
        Mecanum drivetrain = createDrivetrain(h);
        PinpointLocalizer localizer = new PinpointLocalizer(h, pinpointConfig);
        Foresight algorithm = new Foresight(foresightConfig);
        return new Follower(localizer, drivetrain, algorithm);
    }
}
