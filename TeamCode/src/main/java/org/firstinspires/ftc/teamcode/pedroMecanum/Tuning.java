package org.firstinspires.ftc.teamcode.pedroMecanum;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedroMecanum.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedroMecanum.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedroMecanum.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedroMecanum.procedures.Tests;

public class Tuning {
    // Tuners go here




    // @Tuner disabled for the competition-only OpMode menu.
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }
    // @Tuner disabled for the competition-only OpMode menu.
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }
    // @Tuner disabled for the competition-only OpMode menu.
    public static Procedure foresightTuner() {
        return new ForesightTuner((hardwareMap) -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig), (hardwareMap) -> new Mecanum(hardwareMap, Constants.drivetrainConfig));
    }

    // @Tuner disabled for the competition-only OpMode menu.
    public static Procedure tests() {
        return new Tests(hardwareMap -> new Mecanum(hardwareMap, Constants.drivetrainConfig), (hardwareMap -> new PinpointLocalizer(hardwareMap, Constants.localizerConfig)), () -> new Foresight(Constants.foresightConfig));
    }

}
