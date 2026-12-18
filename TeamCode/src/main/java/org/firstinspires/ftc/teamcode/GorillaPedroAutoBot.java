package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.gorillacoder.AbstractBasicBot;
import org.firstinspires.ftc.gorillacoder.BotTask;
import org.firstinspires.ftc.gorillacoder.PedroPathingAutoTask;
import org.firstinspires.ftc.teamcode.pedro.GorillaGobildaWoodFloorDriveConstants;

import java.util.List;

@SuppressWarnings("unused")
@Autonomous( name="Gorilla Pedro Auto", preselectTeleOp = "GorillaBot")
public class GorillaPedroAutoBot extends AbstractGorillaBot {

    protected AbstractBasicBot configureBot() {
        ForesightConfig foresightConfig = GorillaGobildaWoodFloorDriveConstants.foresightConfig;
        super.configureBot();

        follower  = GorillaGobildaWoodFloorDriveConstants.create(this.hardwareMap);
        pedroTask = new PedroPathingAutoTask<>( foresightConfig, follower, new double[]{72, 0, 0}, poses);

        return this;
    }

    protected double[] poses = {
        72, 0, 0,
        60, 0, 0
//        // A 2 foot circle centered 2 feet from the center of blue wall
//        60, 24,   0,
//        72, 36,  90,
//        84, 12, 180,
//        60, 24,   0


//        // A 2 foot circle centered 3 feet from the center of blue wall
//        60, 36,   0,
//        72, 48,  90,
//        84, 24, 180,
//        60, 36,   0
    };

    @Override
    protected List<BotTask<AbstractBasicBot>> getTasks() {
        super.getTasks();

        List<BotTask<AbstractBasicBot>> result = super.getTasks();

        result.addAll(List.of(
            pedroTask
        ));

        return result;
    }

} // class GorillaPedroAutoBot
