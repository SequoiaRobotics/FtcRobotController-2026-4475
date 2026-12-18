package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;
import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.gorillacoder.AbstractBasicBot;
import org.firstinspires.ftc.gorillacoder.BotTask;
import org.firstinspires.ftc.gorillacoder.GobildaPinpointTask;
import org.firstinspires.ftc.gorillacoder.PedroPathingAutoTask;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.pedro.GorillaGobildaWoodFloorDriveConstants;

import java.util.ArrayList;
import java.util.List;

@SuppressWarnings("unused")
public class AbstractGorillaBot extends AbstractBasicBot {

    protected double lastDriveModeSwitchTime = getRuntime();

//    @SuppressWarnings("StatementWithEmptyBody")
    protected void readGamePad() {
    }

    @Override
    protected void updateTelemetry() {
        telemetry.log().clear();

        telemetry.addData("Status", "%s alliance running %s", alliance, runtime);
        telemetry.addData("Camera", "%s %s", visionTask.portalLeft.getCameraState() , visionTask.portalRight.getCameraState());
    }

    @Override
    protected AbstractGorillaBot configureAprilTagProcessors() {
        visionTask.atpBuilderLeft. setCameraPose(cameraPositionLeft,  cameraOrientationLeft);
        visionTask.atpBuilderRight.setCameraPose(cameraPositionRight, cameraOrientationRight);

        return this;
    }

    @Override
    protected List<BotTask<AbstractBasicBot>> getTasks() {
        @SuppressWarnings("UnnecessaryLocalVariable")
        List<BotTask<AbstractBasicBot>> result = new ArrayList<>( List.of(
            pinpointTask,
            visionTask,
            bulkReadTask,
            new TelemetryTask()
        ));

        return result;
    }

    protected AbstractBasicBot configureBot() {
        super.configureBot();

        return this;
    }

    static {
        cameraPositionLeft     = new Position(INCH, -6.5, 7., 10., 0);
        cameraOrientationLeft  = new YawPitchRollAngles(DEGREES, 0, -90, 0, 0);

        cameraPositionRight    = new Position(INCH,  6.5, 7., 10., 0);
        cameraOrientationRight = new YawPitchRollAngles(DEGREES, 0, -90, 0, 0);
    }

    // TODO: Move to AbstractGorillaBot (shared code for all Gorilla Bots, both auto and teleop).
    protected GobildaPinpointTask<AbstractBasicBot> pinpointTask = new GobildaPinpointTask<>();

    protected Follower follower;

    protected PedroPathingAutoTask<AbstractBasicBot> pedroTask;

} // class AbstractGorillaBot
