package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.gorillacoder.AbstractBasicBot;
import org.firstinspires.ftc.gorillacoder.BotTask;
import org.firstinspires.ftc.gorillacoder.PedroPathingAutoTask;
import org.firstinspires.ftc.teamcode.paths.PathUtils;
import org.firstinspires.ftc.teamcode.pedro.GorillaGobildaWoodFloorDriveConstants;

import java.util.ArrayList;
import java.util.List;

@SuppressWarnings("unused")
@Autonomous( name="Gorilla Pedro Auto", preselectTeleOp = "GorillaBot")
public class GorillaPedroAutoBot extends AbstractGorillaBot {

    protected AbstractBasicBot configureBot() {
        ForesightConfig foresightConfig = GorillaGobildaWoodFloorDriveConstants.foresightConfig;
        super.configureBot();

        follower  = GorillaGobildaWoodFloorDriveConstants.create(this.hardwareMap);
        pedroTask = new PedroPathingAutoTask<>( foresightConfig, follower, this.path);

        return this;
    }

    @Override
    protected List<BotTask<AbstractBasicBot>> getTasks() {
        super.getTasks();

        List<BotTask<AbstractBasicBot>> result = super.getTasks();

        result.add(pedroTask);

        return result;
    }

    Path path = (new PathBuilder(72, 0, 12, 12)).buildPath().facingPoint(new Pose(84, 84));

    protected static class PathBuilder {

        public static final double DEFAULT_START_HEADING = -Math.PI/2;

        private final double startX;
        private final double startY;
        private final double startHeading;
        private final double circleRadius;
        private final double circleStartX;
        private final double circleStartY;
        private final double circleCenterX;
        private final double circleCenterY;
        private final int    segmentCount;
        private final int    pointsPerSegment;

        public PathBuilder(
            double startX,
            double startY,
            double forwardDistance,
            double circleRadius
        ) {
            this(
                startX,
                startY,
                DEFAULT_START_HEADING,
                forwardDistance,
                circleRadius,
                PathUtils.DEFAULT_CIRCLE_SEGMENTS,
                PathUtils.DEFAULT_POINTS_PER_SEGMENT
            );
        }

        public PathBuilder(
            double startX,
            double startY,
            double startHeading,
            double forwardDistance,
            double circleRadius,
            int    segmentCount,
            int    pointsPerSegment
        ) {
            if (!Double.isFinite(startX) || !Double.isFinite(startY) || !Double.isFinite(startHeading)) {
                throw new IllegalArgumentException("Start pose must be finite.");
            }
            if (!Double.isFinite(forwardDistance) || forwardDistance <= 0.0) {
                throw new IllegalArgumentException("forwardDistance must be positive and finite: " + forwardDistance);
            }
            if (!Double.isFinite(circleRadius) || circleRadius <= 0.0) {
                throw new IllegalArgumentException("circleRadius must be positive and finite: " + circleRadius);
            }


            this.startX           = startX;
            this.startY           = startY;
            this.startHeading     = startHeading;
            this.circleRadius     = circleRadius;
            this.circleStartX     = startX + forwardDistance * Math.cos(startHeading);
            this.circleStartY     = startY + forwardDistance * Math.sin(startHeading);
            this.circleCenterX    = this.circleStartX + circleRadius * Math.cos(startHeading + Math.PI / 2.0);
            this.circleCenterY    = this.circleStartY + circleRadius * Math.sin(startHeading + Math.PI / 2.0);
            this.segmentCount     = segmentCount;
            this.pointsPerSegment = pointsPerSegment;
        }

        protected List<double[]> buildPathData() {
            List<double[]> data = new ArrayList<>(1 + segmentCount);

            PathUtils.appendLineSegment(
                data,
                startX,
                startY,
                startHeading,
                circleStartX,
                circleStartY,
                startHeading
            );
            return PathUtils.appendCircleSegments(
                data,
                circleStartX,
                circleStartY,
                startHeading,
                circleCenterX,
                circleCenterY,
                circleRadius,
                segmentCount,
                pointsPerSegment
            );
        }

        public Path buildPath() {
            return PathUtils.buildPath(buildPathData());
        }
    } // static class athBuilder

} // class GorillaPedroAutoBot
