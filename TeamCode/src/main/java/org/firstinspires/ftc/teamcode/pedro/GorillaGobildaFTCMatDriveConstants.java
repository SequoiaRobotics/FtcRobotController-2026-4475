package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OTOSConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class GorillaGobildaFTCMatDriveConstants {

    public static MecanumConfig drivetrainConfig = new MecanumConfig(
        config -> {
            config.frontLeftName.set("Drive Front Left");
            config.backLeftName.set("Drive Rear Left");
            config.frontRightName.set("Drive Front Right");
            config.backRightName.set("Drive Rear Right");

            config.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            config.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
            config.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
            config.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

            config.manualBrakeMode.set(true);
        }
    );

    public static OTOSConfig otosConfig = new OTOSConfig(
        config -> {
            config.name.set("otos");
            config.linearUnit.set(INCH);
            config.offset.set(new Pose(0, 0)); // x, y offset from center of bot.
            config.angularScalar.set(1.0);
            config.linearScalar.set(1.0);
        }
    );

    public static PinpointConfig pinpointConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.xPodOffset.set(1.4613213126114974);
        c.yPodOffset.set(-0.052772732231560655);

    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.21508574981474862);
            Controller secondaryTranslationalForward = Controller.proportional(0.07946843735946692);
            Controller primaryTranslationalLateral = Controller.proportional(0.20915171110717426);
            Controller secondaryTranslationalLateral = Controller.proportional(0.07727596861745271);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.017631529257509305));
            c.brake.set(Controller.proportionalFeedforward(0.014986799868882909));

            c.headingFeedback.set(Controller.proportional(2.529373110961546));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04359905869815729, 0.006612189942349988));

            c.linearBrakeCoefficients.set(Matrix.diag(0.04724783274570792, 0.049058640957808326));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.002248925385632235, 0.002048073576021686));

            c.maxAchievableForwardVelocity.set(57.361765225357075);
            c.maxAchievableStrafeVelocity.set(49.36563593608456);
            c.naturalForwardDeceleration.set(44.14230536060839);
            c.naturalStrafeDeceleration.set(56.56152206935031);
        }
    );

    public static Follower create(HardwareMap hardwareMap) {
//        OTOSLocalizer otosLocalizer = new OTOSLocalizer(hardwareMap, otosConfig);
        return new Follower(
            new PinpointLocalizer(hardwareMap, pinpointConfig),
            new Mecanum(hardwareMap, drivetrainConfig),
            new Foresight(foresightConfig)
        );
    }
} // class GorillaGobildaFTCMatDriveConstants