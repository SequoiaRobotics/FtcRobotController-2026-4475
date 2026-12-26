package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.gorillacoder.AbstractBasicBot;
import org.firstinspires.ftc.gorillacoder.BotTask;
import org.firstinspires.ftc.gorillacoder.PedroPathingAutoTask;
import org.firstinspires.ftc.gorillacoder.PedroPathUtils;
import org.firstinspires.ftc.teamcode.pedro.GorillaGobildaFTCMatDriveConstants;

import java.util.ArrayList;
import java.util.List;

/**
 * GorillaPedroAutoBot is a very simple bot. It traverses a path and stops.
 *
 * TBD: create more elaborate behavior:
 * Decouple movement from sending. Do not require the bot to stop to send pollen/nectar into a cell.
 * - If driving across a raised cell for "long enough", and if the bot holds pollen or nectar, send them into the cell.
 * Operate independently of the alliance partner. Do not require explicit cooperation. Avoid interference.
 * - If possible, use vision to detect the location of bunches of pollen, and the type of the pollen bunch.
 * - Dynamically generate paths to pollen bunches. Prefer shorter paths that cross a raised hive.
 * - Select/construct a path to collect the next set of pollen.
 *   Prioritize paths to pollen bunches that will take it past its alliance's raised cell,
 *   if the bot has any pollen or nectar.
 *   Prioritize the nearest pollen bunch if the bot has no pollen or nectar.
 * Reduce human interactions during queueing and init.
 * - Detect field position by reading AprilTags.
 * - Detect alliance from field position.
 * - Determine initial strategy based on field position.
 * - Determine location of alliance partner parking location.
 * - Park where the alliance partner is not located.
 * Permit human interaction to override automated decisions.
 * - Alliance
 * - Initial Strategy
 * - End of autonomous strategy: in particular which side of the box to try to park in.
 *   This permits working with Alliance partners with fixed end of autonomous parking behavior.
 */
@SuppressWarnings("unused")
@Autonomous( name="Gorilla Simple Auto", preselectTeleOp = "GorillaBot")
public class GorillaPedroAutoBot extends AbstractGorillaBot {

    // Maximum speed, as a fraction of full speed, when following the path.
    public static final double MAX_SPEED  =  0.85;

    // Size of a tile.
    public static final double TILE_SIZE  = 24.0;

    // Bot's width and length.
    public static final double BOT_SIZE   = 18.0;

    // Bot center at start.  9 inches from the red wall.
    public static final double START_X    = BOT_SIZE/2;

    // Bot center at start. 15 inches from the audience wall.
    public static final double START_Y    = TILE_SIZE - BOT_SIZE/2;

    // Minimum gap between red wall and bot when it is moving on the circle.
    public static final double GAP        =  3;

    // Circle's radius
    public static final double RADIUS     = 36;

    // Distance bot should move forward on first segment. 39, which puts CIRCLE_START_X at 48, a tile boundary.
    public static final double FORWARD    = GAP + RADIUS;

    // Point where the bot faces along the entire path.
    // - Inside the circles min/max X, so the bot needs to adjust its bearing a lot along the path.
    //   Set to the circle's 84, the circle's max x.
    // - But still along the initial forward line's extension, so that when the path is done,
    //   the left wheels should return the edge of tiles 1.
    public static final double FACING_X   = START_X + FORWARD + RADIUS;
    public static final double FACING_Y   = START_Y;


    protected AbstractBasicBot configureBot() {
        super.configureBot();

        follower  = GorillaGobildaFTCMatDriveConstants.create(this.hardwareMap);
        pedroTask = new PedroPathingAutoTask<>(follower, StartPose, this.path);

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

    // Start with the left wheel along the left side of the first tile.
    // The bot is about 18" square, with the back on the red wall,
    // and so the center of the bot will be 9" from the red wall.
    // and 15 inches from audience wall (24-9).
    static final Pose StartPose = new Pose(START_X, START_Y, 0);

    // Start at the left edge of the first tile along the red wall,
    // facing perpendicular to the red wall and parallel to the audience wall.
    // Drive at 85% max speed facing a point along the initial line's extension.
    // Go forward so the center of the bot is at 48", on the boundary of tiles 2 and 3.
    // Then follow a counterclockwise circle with a 36 inch radius.
    Path path = (new PathBuilder(StartPose, FORWARD, RADIUS))
        .buildPath()
        .facingPoint(new Pose(FACING_X, FACING_Y))
        .with(GorillaGobildaFTCMatDriveConstants.foresightConfig.maxPathSpeed.at(MAX_SPEED));

    protected static class PathBuilder {

        private final Pose   startPose;

        private final double circleRadius;

        private final double forwardDistance;

        public PathBuilder(
            Pose   startPose,
            double forwardDistance,
            double circleRadius
        ) {
            if (!Double.isFinite(startPose.x()) || !Double.isFinite(startPose.y()) || !Double.isFinite(startPose.heading())) {
                throw new IllegalArgumentException("Start pose must be finite.");
            }
            if (!Double.isFinite(forwardDistance) || forwardDistance <= 0.0) {
                throw new IllegalArgumentException("forwardDistance must be positive and finite: " + forwardDistance);
            }
            if (!Double.isFinite(circleRadius) || circleRadius <= 0.0) {
                throw new IllegalArgumentException("circleRadius must be positive and finite: " + circleRadius);
            }

            this.startPose       = startPose;
            this.circleRadius    = circleRadius;
            this.forwardDistance = forwardDistance;
        }

        /**
         * A line forward to the circle, then a full counter-clockwise circle as four quarter-circle
         * cubic Bezier segments. Neighboring quarters share endpoints, and the circle ends where it
         * started.
         */
        protected List<double[]> buildPathData() {
            List<double[]> data = new ArrayList<>(1 + PedroPathUtils.CIRCLE_SEGMENTS);

            double startX        = startPose.x();
            double startY        = startPose.y();
            double startHeading  = startPose.heading();
            double circleStartX  = startX       + forwardDistance * Math.cos(startHeading);
            double circleStartY  = startY       + forwardDistance * Math.sin(startHeading);
            double circleCenterX = circleStartX + circleRadius    * Math.cos(startHeading + Math.PI / 2.0);
            double circleCenterY = circleStartY + circleRadius    * Math.sin(startHeading + Math.PI / 2.0);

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
    } // static class PathBuilder

} // class GorillaPedroAutoBot
