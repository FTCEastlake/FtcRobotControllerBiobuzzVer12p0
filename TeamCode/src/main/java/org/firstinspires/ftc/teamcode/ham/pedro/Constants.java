package org.firstinspires.ftc.teamcode.ham.pedro;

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

public class Constants {

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftRear");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);

        // Add this to enable manual break mode.
        c.manualBrakeMode.set(true);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(6.112559160848303);
        c.yPodOffset.set(2.0994384645477058);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.193297670168551);
            Controller secondaryTranslationalForward = Controller.proportional(0.07141832411840737);
            Controller primaryTranslationalLateral = Controller.proportional(0.28588252084708576);
            Controller secondaryTranslationalLateral = Controller.proportional(0.10562595253135312);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.01577499266704151));
            c.brake.set(Controller.proportionalFeedforward(0.013408743766985283));

            c.headingFeedback.set(Controller.proportional(2.4978928107672895));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03691225796484441, 0.007498557522791526));

            c.linearBrakeCoefficients.set(Matrix.diag(0.059216344636502265, 0.07307775450023352));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0014429771914681773, 0.0013865499868326377));

            c.maxAchievableForwardVelocity.set(64.11583742914578);
            c.maxAchievableStrafeVelocity.set(56.96789343820799);
            c.naturalForwardDeceleration.set(33.77772182030545);
            c.naturalStrafeDeceleration.set(48.67079467212263);
        }
    );

}
