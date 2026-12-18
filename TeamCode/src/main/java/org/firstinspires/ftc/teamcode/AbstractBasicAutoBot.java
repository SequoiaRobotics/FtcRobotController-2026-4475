package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.gorillacoder.AbstractBasicBot;
import org.firstinspires.ftc.gorillacoder.AbstractBotTask;

@SuppressWarnings("unused")
public abstract class AbstractBasicAutoBot extends AbstractBasicBot {

    public abstract static class AutoDriveTask extends AbstractBotTask<AbstractBasicAutoBot> {
    }

    protected AbstractBasicAutoBot configureBot() {
        super.configureBot();

        return this;
    }

} // abstract class AbstractBasicAutoBot
