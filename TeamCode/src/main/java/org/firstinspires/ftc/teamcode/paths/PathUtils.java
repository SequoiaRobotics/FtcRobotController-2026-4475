package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.paths.Path;

import java.io.IOException;
import java.io.Writer;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.StringJoiner;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

public class PathUtils {

    // Minimum segments around a full circle and minimum control points per segment
    public static final int       MIN_CIRCLE_SEGMENTS      = 2;
    public static final int       MIN_POINTS_PER_SEGMENT   = 3;
    public static final int       DEFAULT_CIRCLE_SEGMENTS  = 4;
    public static final int       DEFAULT_POINTS_PER_SEGMENT = 6;

    protected static final double GEOMETRY_TOLERANCE       = 1e-3;

    protected PathUtils() {
    }

    protected static double[][] toArray(List<double[]> segments) {
        if (segments == null) {
            return new double[0][];
        }
        return segments.stream()
            .map(segment -> segment == null ? new double[0] : Arrays.copyOf(segment, segment.length))
            .toArray(double[][]::new);
    }

    protected static double[] resolveInitialPose(
        List<double[]> segments,
        double         startX,
        double         startY,
        double         startHeading
    ) {
        if (segments == null || segments.isEmpty()) {
            return new double[] { startX, startY, startHeading };
        }

        double[] lastSegment = segments.get(segments.size() - 1);
        if (lastSegment == null || lastSegment.length < 4 || (lastSegment.length - 1) % 3 != 0) {
            return new double[] { startX, startY, startHeading };
        }

        int lastIndex = lastSegment.length - 3;
        return new double[] {
            lastSegment[lastIndex],
            lastSegment[lastIndex + 1],
            lastSegment[lastIndex + 2]
        };
    }

    protected static double validateAndComputeStartAngle(
        double poseX,
        double poseY,
        double poseHeading,
        double centerX,
        double centerY,
        double radius
    ) {
        if (radius <= 0.0 || !Double.isFinite(radius)) {
            throw new IllegalArgumentException("radius must be positive and finite: " + radius);
        }
        if (!Double.isFinite(poseX) || !Double.isFinite(poseY) || !Double.isFinite(poseHeading)
            || !Double.isFinite(centerX) || !Double.isFinite(centerY)) {
            throw new IllegalArgumentException("Circle and pose parameters must be finite.");
        }

        double dx       = poseX - centerX;
        double dy       = poseY - centerY;
        double distance = Math.hypot(dx, dy);
        if (Math.abs(distance - radius) > GEOMETRY_TOLERANCE) {
            throw new IllegalArgumentException(
                "Pose (" + poseX + ", " + poseY + ") must lie on circle centered at ("
                    + centerX + ", " + centerY + ") with radius " + radius
            );
        }

        // The direction of travel entering the circle must be tangent to it. The circle is driven
        // counter-clockwise, so the tangent is 90 degrees counter-clockwise from the radius.
        double angleOnCircle = Math.atan2(dy, dx);
        double tangent       = angleOnCircle + Math.PI / 2.0;
        double headingDelta  = Math.atan2(
            Math.sin(poseHeading - tangent),
            Math.cos(poseHeading - tangent)
        );
        if (Math.abs(headingDelta) > GEOMETRY_TOLERANCE) {
            throw new IllegalArgumentException(
                "Pose heading " + poseHeading + " must match circle tangent " + tangent
            );
        }

        return angleOnCircle;
    }

    protected static class CircleBuilderAccumulator {
        public final double initialHeading;
        public final double headingStep;
        public final double circleStartAngle;
        public final double centerX;
        public final double centerY;
        public final double radius;
        public final int    stepCount;
        public int          stepIndex;
        public int          lastIndex;

        protected CircleBuilderAccumulator(
            double initialHeading,
            double headingStep,
            double circleStartAngle,
            double centerX,
            double centerY,
            double radius,
            int    stepCount
        ) {
            if (stepCount < MIN_CIRCLE_SEGMENTS * MIN_POINTS_PER_SEGMENT) {
                throw new IllegalArgumentException(
                    "stepCount must be at least " + (MIN_CIRCLE_SEGMENTS * MIN_POINTS_PER_SEGMENT) + ": " + stepCount
                );
            }
            this.initialHeading   = initialHeading;
            this.headingStep      = headingStep;
            this.circleStartAngle = circleStartAngle;
            this.centerX          = centerX;
            this.centerY          = centerY;
            this.radius           = radius;
            this.stepCount        = stepCount;
            this.stepIndex        = 0;
            this.lastIndex        = -1;
        }

        protected int advance() {
            lastIndex = stepIndex;
            stepIndex = (stepIndex + 1) % stepCount;
            return stepIndex;
        }

        protected double heading(int index) {
            if (index < 0 || stepCount <= index) {
                throw new IllegalArgumentException(
                    "index must be in [0, " + (stepCount - 1) + "]: " + index
                );
            }
            return initialHeading + index * headingStep;
        }

        protected double heading() {
            return heading(stepIndex);
        }

        protected double circleAngle(int index) {
            return circleStartAngle + (heading(index) - initialHeading);
        }

        protected double circleAngle() {
            return circleAngle(stepIndex);
        }

        protected double x(int index) {
            return centerX + radius * Math.cos(circleAngle(index));
        }

        protected double x() {
            return x(stepIndex);
        }

        protected double y(int index) {
            return centerY + radius * Math.sin(circleAngle(index));
        }

        protected double y() {
            return y(stepIndex);
        }

        protected double lastX() {
            return x(lastIndex);
        }

        protected double lastY() {
            return y(lastIndex);
        }

        protected double lastHeading() {
            return heading(lastIndex);
        }
    }

    protected static double[] buildCircleSegment(
        CircleBuilderAccumulator acc,
        double                   firstX,
        double                   firstY,
        double                   firstHeading,
        int                      pointsPerSegment
    ) {
        // 1 type double + 1 start point (3 doubles) + pointsPerSegment points (3 * pointsPerSegment doubles)
        double[] segment = new double[1 + (1 + pointsPerSegment) * 3];
        int      index   = 0;

        segment[index++] = PathType.BEZIER.value;
        segment[index++] = firstX;
        segment[index++] = firstY;
        segment[index++] = firstHeading;

        int pointIndex = index;
        IntStream.range(0, pointsPerSegment)
            .forEach(step -> {
                int base = pointIndex + step * 3;
                segment[base]     = acc.x();
                segment[base + 1] = acc.y();
                segment[base + 2] = acc.heading();
                acc.advance();
            });

        return segment;
    }

    public static List<double[]> appendLineSegment(
        List<double[]> segments,
        double         startX,
        double         startY,
        double         startHeading,
        double         endX,
        double         endY,
        double         endHeading
    ) {
        List<double[]> targetSegments = segments == null ? new ArrayList<>() : segments;
        targetSegments.add(
            new double[] {
                PathType.LINE.value,
                startX,
                startY,
                startHeading,
                endX,
                endY,
                endHeading
            }
        );
        return targetSegments;
    }

    public static List<double[]> appendCircleSegments(
        List<double[]> segments,
        double         startX,
        double         startY,
        double         startHeading,
        double         centerX,
        double         centerY,
        double         radius
    ) {
        return appendCircleSegments(
            segments,
            startX,
            startY,
            startHeading,
            centerX,
            centerY,
            radius,
            DEFAULT_CIRCLE_SEGMENTS,
            DEFAULT_POINTS_PER_SEGMENT
        );
    }

    public static List<double[]> appendCircleSegments(
        List<double[]> segments,
        double         startX,
        double         startY,
        double         startHeading,
        double         centerX,
        double         centerY,
        double         radius,
        int            segmentCount,
        int            pointsPerSegment
    ) {
        if (segmentCount < MIN_CIRCLE_SEGMENTS) {
            throw new IllegalArgumentException(
                "segmentCount must be at least " + MIN_CIRCLE_SEGMENTS + ": " + segmentCount
            );
        }
        if (pointsPerSegment < MIN_POINTS_PER_SEGMENT) {
            throw new IllegalArgumentException(
                "pointsPerSegment must be at least " + MIN_POINTS_PER_SEGMENT + ": " + pointsPerSegment
            );
        }

        List<double[]> targetSegments   = segments == null ? new ArrayList<>() : segments;
        double[]       initialPose      = resolveInitialPose(targetSegments, startX, startY, startHeading);
        double         firstX           = initialPose[0];
        double         firstY           = initialPose[1];
        double         firstHeading     = initialPose[2];
        double         circleStartAngle = validateAndComputeStartAngle(
            firstX,
            firstY,
            firstHeading,
            centerX,
            centerY,
            radius
        );

        int                      totalSteps  = segmentCount * pointsPerSegment;
        double                   headingStep = (2.0 * Math.PI) / totalSteps;
        CircleBuilderAccumulator acc         = new CircleBuilderAccumulator(
            firstHeading,
            headingStep,
            circleStartAngle,
            centerX,
            centerY,
            radius,
            totalSteps
        );

        IntStream.range(0, segmentCount)
            .forEach(segmentIndex -> {
                double segStartX       = segmentIndex == 0 ? firstX : acc.x();
                double segStartY       = segmentIndex == 0 ? firstY : acc.y();
                double segStartHeading = segmentIndex == 0 ? firstHeading : acc.heading();
                targetSegments.add(buildCircleSegment(acc, segStartX, segStartY, segStartHeading, pointsPerSegment));
            });

        return targetSegments;
    }

    public static void printPathData(Writer out, List<double[]> data) throws IOException {
        if (out == null) {
            throw new IllegalArgumentException("Writer must not be null.");
        }
        if (data == null) {
            out.write("null");
            out.write(System.lineSeparator());
            return;
        }

        String lineEnd = System.lineSeparator();
        String output  = IntStream.range(0, data.size())
            .mapToObj(index -> "Segment " + index + ": " + renderSegment(data.get(index)))
            .collect(Collectors.joining(lineEnd));

        out.write(output);
        if (!output.isEmpty()) {
            out.write(lineEnd);
        }
    }

    public static void printJavaForPathData(Writer out, List<double[]> data) throws IOException {
        if (out == null) {
            throw new IllegalArgumentException("Writer must not be null.");
        }

        String lineEnd = System.lineSeparator();
        if (data == null) {
            out.write("new double[0][]");
            out.write(lineEnd);
            return;
        }

        String javaForData = data.stream()
            .map(segment -> {
                if (segment == null) {
                    return "    new double[0]";
                }
                String values = Arrays.stream(segment)
                    .mapToObj(value -> String.format(Locale.ROOT, "%.6f", value))
                    .collect(Collectors.joining(", "));
                return "    new double[] { " + values + " }";
            })
            .collect(Collectors.joining("," + lineEnd));

        String output = javaForData.isEmpty()
            ? "new double[][] {}"
            : "new double[][] {" + lineEnd + javaForData + lineEnd + "}";

        out.write(output);
        out.write(lineEnd);
    }

    protected static String renderSegment(double[] segment) {
        if (segment == null) {
            return "null";
        }

        // Points start at index 1 (index 0 is the segment type), 3 values (x, y, heading) each.
        // A plain loop rather than 3-arg IntStream.iterate, which is Java 9+ (the SDK targets Java 8).
        StringJoiner result = new StringJoiner(", ");
        for (int pointIndex = 0, i = 1; i + 2 < segment.length; pointIndex++, i += 3) {
            result.add(pointIndex + ":(" + segment[i] + "," + segment[i + 1] + "," + segment[i + 2] + ")");
        }
        return result.toString();
    }

    public static Path buildPath(List<double[]> data) {
        if (data == null || data.isEmpty()) {
            throw new IllegalArgumentException("Path data must not be null or empty.");
        }

        double[][] pathMatrix = toArray(data);
        Path[]     paths      = Arrays.stream(pathMatrix)
            .map(segmentData -> PathType.fromValue(segmentData[0]).create(segmentData))
            .toArray(Path[]::new);

        return Paths.path(paths);
    }
} // class PathUtils
