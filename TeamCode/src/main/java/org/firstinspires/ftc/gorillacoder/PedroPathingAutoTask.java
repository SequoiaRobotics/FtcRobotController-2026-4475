package org.firstinspires.ftc.gorillacoder;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.RobotLog;

public class PedroPathingAutoTask<OpModeT extends AbstractOpMode<OpModeT>> extends AbstractOpMode.AbstractOpModeTask<OpModeT> {
    public PedroPathingAutoTask(ForesightConfig foresightConfig, Follower follower, Path path) {
        this.foresightConfig = foresightConfig;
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
        this.frequencyMillis(50); // adjust motors every 10ms, 100/second

        follower.setPose(this.startPose);

        RobotLog.ii(AbstractOpMode.GORILLA_CORE, "PedroPathingAutoTask init: done");
        return this;
    }

    protected ForesightConfig foresightConfig;
    protected Follower follower;
    protected double[] poseData;

    protected Pose     startPose;

    protected Path path;

} // class PedroPathingAutoTask
