package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.gorillacoder.AbstractBasicBot;
import org.firstinspires.ftc.gorillacoder.BotTask;
import org.firstinspires.ftc.gorillacoder.PedroPathingAutoTask;
import org.firstinspires.ftc.gorillacoder.PedroPathUtils;
import org.firstinspires.ftc.teamcode.pedro.GorillaGobildaWoodFloorDriveConstants;

import java.util.ArrayList;
import java.util.List;

@SuppressWarnings("unused")
@Autonomous( name="Gorilla Pedro Auto", preselectTeleOp = "GorillaBot")
public class GorillaPedroAutoBot extends AbstractGorillaBot {

    // Maximum speed, as a fraction of full speed, when following the path.
    public static final double MAX_SPEED = 0.33;

    protected AbstractBasicBot configureBot() {
        super.configureBot();

        follower  = GorillaGobildaWoodFloorDriveConstants.create(this.hardwareMap);
        pedroTask = new PedroPathingAutoTask<>(follower, this.path);

        return this;
    }

    @Override
    protected List<BotTask<AbstractBasicBot>> getTasks() {
        List<BotTask<AbstractBasicBot>> result = super.getTasks();

        // The follower reads the Pinpoint itself. A second reader only costs loop time.
        result.remove(pinpointTask);
        result.add(pedroTask);

        return result;
    }

    // Start midway along the red wall (0, 72), facing the center of the field (heading 0), drive
    // forward 18 inches, then circle with a 12 inch radius. The speed cap is a path modifier: it
    // applies only while this path is followed. See https://pedropathing.com/docs/pathing/guide/modifiers
    Path path = (new PathBuilder(0, 72, 0, 18, 12))
        .buildPath()
        .facingPoint(new Pose(84, 84))
        .with(GorillaGobildaWoodFloorDriveConstants.foresightConfig.maxPathSpeed.at(MAX_SPEED));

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
                circleRadius
            );
        }

        public PathBuilder(
            double startX,
            double startY,
            double startHeading,
            double forwardDistance,
            double circleRadius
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
        }

        /**
         * A line forward to the circle, then a full counter-clockwise circle as four quarter-circle
         * cubic Bezier segments. Neighbouring quarters share endpoints, and the circle ends where it
         * started.
         */
        protected List<double[]> buildPathData() {
            List<double[]> data = new ArrayList<>(1 + PedroPathUtils.CIRCLE_SEGMENTS);

            PedroPathUtils.appendLineSegment(
                data,
                startX,
                startY,
                circleStartX,
                circleStartY
            );
            return PedroPathUtils.appendCircleSegments(
                data,
                circleStartX,
                circleStartY,
                startHeading,
                circleCenterX,
                circleCenterY,
                circleRadius
            );
        }

        public Path buildPath() {
            return PedroPathUtils.buildPath(buildPathData());
        }
    } // static class athBuilder

} // class GorillaPedroAutoBot
