package org.firstinspires.ftc.teamcode.egg.pedro;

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
        c.xPodOffset.set(-2.7212458332692546);
        c.yPodOffset.set(-6.1999812088613435);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.22624061357795294);
            Controller secondaryTranslationalForward = Controller.proportional(0.08358986145652164);
            Controller primaryTranslationalLateral = Controller.proportional(0.3444378615342443);
            Controller secondaryTranslationalLateral = Controller.proportional(0.1272605862877389);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.01663367203860995));
            c.brake.set(Controller.proportionalFeedforward(0.014138621232818458));

            c.headingFeedback.set(Controller.proportional(3.8367395670817017));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.038081093239994625, 0.005073161618043047));

            c.linearBrakeCoefficients.set(Matrix.diag(0.07271999928506737, 0.06246244153674511));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0012937168039401279, 0.0015317609237130326));

            c.maxAchievableForwardVelocity.set(62.229312344722494);
            c.maxAchievableStrafeVelocity.set(52.396551701486466);
            c.naturalForwardDeceleration.set(35.50139024003765);
            c.naturalStrafeDeceleration.set(47.51003454670519);
        }
    );
}