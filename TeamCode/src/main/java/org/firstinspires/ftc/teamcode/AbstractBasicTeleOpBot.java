package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.gorillacoder.AbstractBasicBot;
import org.firstinspires.ftc.gorillacoder.AbstractBotTask;
import org.firstinspires.ftc.gorillacoder.BotTask;

import java.util.ArrayList;
import java.util.List;

@SuppressWarnings("unused")
public abstract class AbstractBasicTeleOpBot extends AbstractBasicBot {

    public abstract static class TeleOpDriveTask extends AbstractBotTask<AbstractBasicBot> {
    }

    @Override
    protected AbstractBasicBot configureBot() {
        return super.configureBot();
    }

    protected abstract void readGamePad();

//    TO DO: DELETE! Perhaps delete the entire task.
//    protected class GamePadTask extends TeleOpDriveTask {
//        @Override
//        public GamePadTask run() {
//            DriveMode priorDriveMode = opMode.driveMode;
//            readGamePad();
//            if (priorDriveMode != opMode.driveMode) {
//                disable(driveTasks.get(priorDriveMode));
//                enable(driveTasks.get(opMode.driveMode));
//            }
//
//            return this;
//        }
//
//        @Override
//        public GamePadTask init() {
//            frequencyMillis(5); // Every 5 ms, 200/second.
//            return this;
//        }
//    } // class GamePadTask
//
//    @Override
//    protected List<BotTask<AbstractBasicBot>> getTasks() {
//        @SuppressWarnings("UnnecessaryLocalVariable")
//        List<BotTask<AbstractBasicBot>> result = new ArrayList<BotTask<AbstractBasicBot>>( List.of(
//            gamePadTask,
//            visionTask,
//            drivePovTask,
//            new TelemetryTask()
//        ));
//
//        return result;
//    }
//
//    protected GamePadTask gamePadTask   = new GamePadTask();

} // abstract class AbstractBasicTeleOpBot
