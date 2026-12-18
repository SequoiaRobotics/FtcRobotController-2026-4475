package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.paths.Path;

import java.util.ArrayList;
import java.util.List;

public class AutoPathBuilder {

    public static final double DEFAULT_START_HEADING = 0.0;

    private final double startX;
    private final double startY;
    private final double startHeading;
    private final double forwardDistance;
    private final double circleRadius;
    private final double circleStartX;
    private final double circleStartY;
    private final double circleCenterX;
    private final double circleCenterY;
    private final int    segmentCount;
    private final int    pointsPerSegment;

    public AutoPathBuilder(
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

    public AutoPathBuilder(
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

        double computedCircleStartX  = startX + forwardDistance * Math.cos(startHeading);
        double computedCircleStartY  = startY + forwardDistance * Math.sin(startHeading);
        double computedCircleCenterX = computedCircleStartX + circleRadius * Math.cos(startHeading + Math.PI / 2.0);
        double computedCircleCenterY = computedCircleStartY + circleRadius * Math.sin(startHeading + Math.PI / 2.0);

        this.startX           = startX;
        this.startY           = startY;
        this.startHeading     = startHeading;
        this.forwardDistance  = forwardDistance;
        this.circleRadius     = circleRadius;
        this.circleStartX     = computedCircleStartX;
        this.circleStartY     = computedCircleStartY;
        this.circleCenterX    = computedCircleCenterX;
        this.circleCenterY    = computedCircleCenterY;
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
} // class AutoPathBuilder
