package org.firstinspires.ftc.gorillacoder;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.RobotLog;

public class PedroPathingAutoTask<OpModeT extends AbstractOpMode<OpModeT>> extends AbstractOpMode.AbstractOpModeTask<OpModeT> {
    public PedroPathingAutoTask(Follower follower, Path path) {
        this.follower        = follower;
        this.startPose       = path.get(0);
        this.path            = path;
    }

    @Override
    public PedroPathingAutoTask<OpModeT> start() {
        super.start();

        this.follower.follow( this.path );

        return this;
    }

    @Override
    public PedroPathingAutoTask<OpModeT> run() {

        super.run();
        this.follower.update();

        return this;
    }

    @Override
    public PedroPathingAutoTask<OpModeT> init() {
        RobotLog.ii(AbstractOpMode.GORILLA_CORE, "PedroPathingAutoTask init: start");
        super.init();
        this.frequencyMillis(10); // update the follower every 10ms, 100/second

        follower.setPose(this.startPose);

        RobotLog.ii(AbstractOpMode.GORILLA_CORE, "PedroPathingAutoTask init: done");
        return this;
    }

    protected Follower follower;

    protected Pose     startPose;

    protected Path path;

} // class PedroPathingAutoTask
