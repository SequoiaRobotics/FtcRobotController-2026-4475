package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

public class GorillaGobildaBotTuning {

    @Tuner(name="Gorilla Gobilda Bot Mecanum Tuner")
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner(name="Gorilla Gobilda Bot Pinpoint Tuner")
    public static Procedure pinpointTuner() {
        return new PinpointTuner();
    }

    @Tuner(name="Gorilla Gobilda Bot Foresight Tuner")
    public static Procedure foresightTuner() {
        return new ForesightTuner((hardwareMap) -> new PinpointLocalizer(hardwareMap, GorillaGobildaFTCMatDriveConstants.pinpointConfig), (hardwareMap) -> new Mecanum(hardwareMap, GorillaGobildaFTCMatDriveConstants.drivetrainConfig));
    }

    @Tuner(name="Gorilla Gobilda Bot Tests")
    public static Procedure tests() {
        return new Tests(hardwareMap -> new Mecanum(hardwareMap, GorillaGobildaFTCMatDriveConstants.drivetrainConfig), (hardwareMap -> new PinpointLocalizer(hardwareMap, GorillaGobildaFTCMatDriveConstants.pinpointConfig)), () -> new Foresight(GorillaGobildaFTCMatDriveConstants.foresightConfig));
    }

} // class GorillaGobildaBotTuning
