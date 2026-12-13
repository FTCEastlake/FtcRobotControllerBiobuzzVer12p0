package org.firstinspires.ftc.teamcode.egg.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.common.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.common.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.common.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.common.pedro.procedures.Tests;

public class Tuning {

    public static String robotName = "Egg";

    // Uncomment the following methods to enable the tuners for this robot.
    // http://192.168.43.1:10158/

     @Tuner
     public static Procedure mecanumTuner() {
         return new MecanumTuner(robotName);
     }

    @Tuner
    public static Procedure tests() {
        return new Tests(robotName, hardwareMap ->
                new Mecanum(hardwareMap, Constants.drivetrainConfig), null, null);
    }

    @Tuner
    public static Procedure pinpointTuner() {
        return new PinpointTuner(robotName);
    }

    @Tuner
    public static Procedure foresightTuner() {
        return new ForesightTuner(robotName, (hardwareMap) ->
                new PinpointLocalizer(hardwareMap, Constants.localizerConfig),
                (hardwareMap) -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

}
