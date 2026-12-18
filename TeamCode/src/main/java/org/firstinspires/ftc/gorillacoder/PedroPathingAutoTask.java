package org.firstinspires.ftc.gorillacoder;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.RobotLog;

public class PedroPathingAutoTask<OpModeT extends AbstractOpMode<OpModeT>> extends AbstractOpMode.AbstractOpModeTask<OpModeT> {
    public PedroPathingAutoTask(ForesightConfig foresightConfig, Follower follower, double[] startPoseData, double[] poseData) {
        this.foresightConfig = foresightConfig;
        this.follower        = follower;
        this.startPoseData   = startPoseData;
        this.poseData        = poseData;
        this.poses           = new Pose[poseData.length/3];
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

        PoseFactory factory = PoseFactory.degrees();
        this.startPose = factory.of(this.startPoseData[0], this.startPoseData[1], this.startPoseData[2]);
        for (int poseIndex = 0, poseDataIndex = 0; poseIndex < this.poses.length; poseIndex++, poseDataIndex += 3) {
            Pose pose = factory.of(poseData[poseDataIndex + 0], poseData[poseDataIndex + 1], poseData[poseDataIndex + 2]);
            this.poses[poseIndex] = pose;
        }

        follower.setPose(this.startPose);
//        this.path = Paths.curve(this.poses)
        this.path = Paths.line(this.poses[0], this.poses[1])
            .facingPoint(this.startPose)
            .with(
                this.foresightConfig.maxVelocityConstraint.at(.5)
            );

        RobotLog.ii(AbstractOpMode.GORILLA_CORE, "PedroPathingAutoTask init: done");
        return this;
    }

    protected ForesightConfig foresightConfig;
    protected Follower follower;
    protected double[] startPoseData;
    protected double[] poseData;

    protected Pose     startPose;

    protected Pose[]   poses;

    protected Path path;

} // class PedroPathingAutoTask
