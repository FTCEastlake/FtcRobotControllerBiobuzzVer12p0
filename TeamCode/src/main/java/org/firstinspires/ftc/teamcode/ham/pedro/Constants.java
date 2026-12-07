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
        c.xPodOffset.set(-6.112559160848303);
        c.yPodOffset.set(-2.0994384645477058);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.19316957069437185);
            Controller secondaryTranslationalForward = Controller.proportional(0.07137099478557915);
            Controller primaryTranslationalLateral = Controller.proportional(0.2878998671438238);
            Controller secondaryTranslationalLateral = Controller.proportional(0.106371308083512);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.016478039647851345));
            c.brake.set(Controller.proportionalFeedforward(0.014006333700673643));

            c.headingFeedback.set(Controller.proportional(3.1604970399219274));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.042686964651121304, 0.006025161761096361));

            c.linearBrakeCoefficients.set(Matrix.diag(0.04107469895754716, 0.053262340980118894));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0021286589873546102, 0.0020830716394569133));

            c.maxAchievableForwardVelocity.set(62.00271854660241);
            c.maxAchievableStrafeVelocity.set(54.6560716770421);
            c.naturalForwardDeceleration.set(36.26240579045297);
            c.naturalStrafeDeceleration.set(48.26975451389395);
        }
    );

}
