package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.navigation.AngleUnit.DEGREES;
import static org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit.INCH;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.gorillacoder.AbstractBasicBot;
import org.firstinspires.ftc.gorillacoder.BotTask;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

import java.util.List;

@SuppressWarnings("unused")
@Autonomous( name="Gorilla Pedro Auto", preselectTeleOp = "GorillaDriveBot")
public class GorillaPedroAutoBot extends AbstractBasicAutoBot {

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
    protected GorillaPedroAutoBot configureAprilTagProcessors() {
        visionTask.atpBuilderLeft. setCameraPose(cameraPositionLeft,  cameraOrientationLeft);
        visionTask.atpBuilderRight.setCameraPose(cameraPositionRight, cameraOrientationRight);

        return this;
    }

    @Override
    protected List<BotTask<AbstractBasicBot>> getTasks() {
        List<BotTask<AbstractBasicBot>> result = super.getTasks();

        result.add((pinpointTask));

        return result;
    }

    protected AbstractBasicAutoBot configureBot() {
        super.configureBot();
        return this;
    }

    static {
        cameraPositionLeft     = new Position(INCH, -6.5, 7., 10., 0);
        cameraOrientationLeft  = new YawPitchRollAngles(DEGREES, 0, -90, 0, 0);

        cameraPositionRight    = new Position(INCH,  6.5, 7., 10., 0);
        cameraOrientationRight = new YawPitchRollAngles(DEGREES, 0, -90, 0, 0);
    }

    // TBD: protected PedroPathingAutoTask<AbstractBasicDriveBot> pedroTask = new PedroPathingAutoTask<AbstractBasicDriveBot>(poses);

} // class GorillaPedroAutoBot
