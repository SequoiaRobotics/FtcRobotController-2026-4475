package org.firstinspires.ftc.gorillacoder;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.RobotLog;

/**
 * A PedroPathingAutoTask will follow a Pedro Path.
 *
 * PedroPathingAutoTask subsumes GobildaPinpointTask.
 * An OpMode should disable the GobildaPinpointTask while a PedroPathingAutoTask is enabled.
 *
 * @param <OpModeT>
 */
public class PedroPathingAutoTask<OpModeT extends AbstractOpMode<OpModeT>> extends AbstractOpMode.AbstractOpModeTask<OpModeT> {
    public PedroPathingAutoTask(Follower follower, Pose startPose, Path path) {
        this.follower        = follower;
        this.startPose       = startPose;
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
        logPose();

        return this;
    }

    /**
     * Log the follower's pose, the closest point on the path (the target), and the progress along
     * the path. Heading is in degrees. Use this to compare the path the follower thinks the bot
     * drove with the path the bot actually drove on the floor.
     */
    protected void logPose() {
        Pose pose    = follower.pose();
        Pose closest = follower.closestPose();
        RobotLog.ii(
            AbstractOpMode.GORILLA_CORE,
            "PedroPose busy=%b pose=(%.2f, %.2f, %.1f) closest=(%.2f, %.2f, %.1f) completion=%.3f remaining=%.2f",
            follower.isBusy(),
            pose.x(), pose.y(), Math.toDegrees(pose.heading()),
            closest.x(), closest.y(), Math.toDegrees(closest.heading()),
            follower.completion(),
            follower.remainingDistance()
        );
    }

    @Override
    public PedroPathingAutoTask<OpModeT> init() {
        RobotLog.ii(AbstractOpMode.GORILLA_CORE, "PedroPathingAutoTask init: start");
        super.init();
        this.frequencyMillis(25); // update the follower every 25ms, about 40/second

        follower.setPose(this.startPose);

        RobotLog.ii(AbstractOpMode.GORILLA_CORE, "PedroPathingAutoTask init: done");
        return this;
    }

    protected Follower follower;

    protected Pose     startPose;

    protected Path     path;

} // class PedroPathingAutoTask
