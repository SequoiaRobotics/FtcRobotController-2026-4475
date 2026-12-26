package org.firstinspires.ftc.gorillacoder;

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

/**
 * Pedro path utility functions
 *
 * Represent Paths as a List of segments.
 * Each segment is a double[]: index 0 holds its PedroPathType value, followed by its points as (x, y) pairs.
 * Points carry no heading, Pedro computes the heading through each point.
 * Robot bearing through the path is defined by Pedros "interpolation" functions.
 */
public class PedroPathUtils {

    public static final int       DOUBLES_PER_POINT       = 2;

    // A circle is defined by four quarter-circle cubic Bezier segments.
    public static final int       CIRCLE_SEGMENTS         = 4;

    protected static final double CIRCLE_SEGMENT_SWEEP    = Math.PI / 2.0;

    protected static final double GEOMETRY_TOLERANCE      = 1e-3;

    protected PedroPathUtils() {
    }

    protected static double[][] toArray(List<double[]> segments) {
        if (segments == null) {
            return new double[0][];
        }
        return segments.stream()
            .map(segment -> segment == null ? new double[0] : Arrays.copyOf(segment, segment.length))
            .toArray(double[][]::new);
    }

    /**
     * Where the next segment starts, and the direction of travel there, as { x, y, direction }.
     *
     * With no previous segment, this is the given start. Otherwise, it is the end of the last segment,
     * traveling in the direction of its last two points (the end tangent of a line or Bézier curve).
     */
    protected static double[] resolveEntry(
        List<double[]> segments,
        double         startX,
        double         startY,
        double         startDirection
    ) {
        if (segments == null || segments.isEmpty()) {
            return new double[] { startX, startY, startDirection };
        }

        double[] lastSegment = segments.get(segments.size() - 1);
        if (lastSegment == null
            || lastSegment.length < 1 + 2 * DOUBLES_PER_POINT
            || (lastSegment.length - 1) % DOUBLES_PER_POINT != 0) {
            return new double[] { startX, startY, startDirection };
        }

        int    endIndex   = lastSegment.length - DOUBLES_PER_POINT;
        int    priorIndex = endIndex - DOUBLES_PER_POINT;
        double dx         = lastSegment[endIndex]     - lastSegment[priorIndex];
        double dy         = lastSegment[endIndex + 1] - lastSegment[priorIndex + 1];
        double direction  = (dx == 0.0 && dy == 0.0) ? startDirection : Math.atan2(dy, dx);

        return new double[] { lastSegment[endIndex], lastSegment[endIndex + 1], direction };
    }

    protected static double validateAndComputeStartAngle(
        double entryX,
        double entryY,
        double entryDirection,
        double centerX,
        double centerY,
        double radius
    ) {
        if (radius <= 0.0 || !Double.isFinite(radius)) {
            throw new IllegalArgumentException("radius must be positive and finite: " + radius);
        }
        if (!Double.isFinite(entryX) || !Double.isFinite(entryY) || !Double.isFinite(entryDirection)
            || !Double.isFinite(centerX) || !Double.isFinite(centerY)) {
            throw new IllegalArgumentException("Circle and entry parameters must be finite.");
        }

        double dx       = entryX - centerX;
        double dy       = entryY - centerY;
        double distance = Math.hypot(dx, dy);
        if (Math.abs(distance - radius) > GEOMETRY_TOLERANCE) {
            throw new IllegalArgumentException(
                "Entry point (" + entryX + ", " + entryY + ") must lie on circle centered at ("
                    + centerX + ", " + centerY + ") with radius " + radius
            );
        }

        // The direction of travel entering the circle must be tangent to it. The circle is driven
        // counter-clockwise, so the tangent is 90 degrees counter-clockwise from the radius.
        double angleOnCircle  = Math.atan2(dy, dx);
        double tangent        = angleOnCircle + Math.PI / 2.0;
        double directionDelta = Math.atan2(
            Math.sin(entryDirection - tangent),
            Math.cos(entryDirection - tangent)
        );
        if (Math.abs(directionDelta) > GEOMETRY_TOLERANCE) {
            throw new IllegalArgumentException(
                "Entry direction " + entryDirection + " must match circle tangent " + tangent
            );
        }

        return angleOnCircle;
    }

    /**
     * One arc of a circle as a cubic Bezier segment: { BEZIER, p0, p1, p2, p3 }.
     *
     * p0 and p3 are the arc's endpoints on the circle. The middle control points p1 and p2 lie on the
     * tangents at p0 and p3, at distance k * radius, with k = 4/3 tan(sweep / 4). This is the standard
     * cubic approximation of a circular arc; for a quarter circle it stays within 0.03% of the radius.
     *
     * The caller passes the endpoints explicitly so that neighboring arcs share them exactly.
     */
    protected static double[] buildCircleSegment(
        double radius,
        double startX,
        double startY,
        double startAngle,
        double endX,
        double endY,
        double endAngle
    ) {
        double handle = 4.0 / 3.0 * Math.tan((endAngle - startAngle) / 4.0) * radius;

        return new double[] {
            PedroPathType.BEZIER.value,
            startX,                               startY,
            startX - handle * Math.sin(startAngle), startY + handle * Math.cos(startAngle),
            endX   + handle * Math.sin(endAngle),   endY   - handle * Math.cos(endAngle),
            endX,                                 endY
        };
    }

    public static List<double[]> appendLineSegment(
        List<double[]> segments,
        double         startX,
        double         startY,
        double         endX,
        double         endY
    ) {
        List<double[]> targetSegments = segments == null ? new ArrayList<>() : segments;
        targetSegments.add(new double[] { PedroPathType.LINE.value, startX, startY, endX, endY });
        return targetSegments;
    }

    /**
     * Append a full counter-clockwise circle as four quarter-circle cubic Bezier segments.
     *
     * The circle starts (and ends) where the previous segment ends, or at (startX, startY) traveling
     * in startDirection if there is no previous segment. The direction of travel there must be tangent
     * to the circle.
     */
    public static List<double[]> appendCircleSegments(
        List<double[]> segments,
        double         startX,
        double         startY,
        double         startDirection,
        double         centerX,
        double         centerY,
        double         radius
    ) {
        List<double[]> targetSegments   = segments == null ? new ArrayList<>() : segments;
        double[]       entry            = resolveEntry(targetSegments, startX, startY, startDirection);
        double         circleStartAngle = validateAndComputeStartAngle(
            entry[0],
            entry[1],
            entry[2],
            centerX,
            centerY,
            radius
        );

        // The quarters' endpoints, shared by neighboring quarters. The first and last are both the
        // entry point, so the circle closes exactly where it started.
        double[][] endpoints = IntStream.rangeClosed(0, CIRCLE_SEGMENTS)
            .mapToObj(index -> (index == 0 || index == CIRCLE_SEGMENTS)
                ? new double[] { entry[0], entry[1] }
                : new double[] {
                    centerX + radius * Math.cos(circleStartAngle + index * CIRCLE_SEGMENT_SWEEP),
                    centerY + radius * Math.sin(circleStartAngle + index * CIRCLE_SEGMENT_SWEEP)
                })
            .toArray(double[][]::new);

        IntStream.range(0, CIRCLE_SEGMENTS)
            .mapToObj(index -> buildCircleSegment(
                radius,
                endpoints[index][0],
                endpoints[index][1],
                circleStartAngle + index       * CIRCLE_SEGMENT_SWEEP,
                endpoints[index + 1][0],
                endpoints[index + 1][1],
                circleStartAngle + (index + 1) * CIRCLE_SEGMENT_SWEEP
            ))
            .forEach(targetSegments::add);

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

    protected static String renderSegment(double[] segment) {
        if (segment == null) {
            return "null";
        }

        // Points start at index 1 (index 0 is the segment type), as (x, y) pairs.
        // A plain loop rather than 3-arg IntStream.iterate, which is Java 9+ (the SDK targets Java 8).
        StringJoiner result = new StringJoiner(", ");
        for (int pointIndex = 0, i = 1; i + 1 < segment.length; pointIndex++, i += DOUBLES_PER_POINT) {
            result.add(pointIndex + ":(" + segment[i] + "," + segment[i + 1] + ")");
        }
        return result.toString();
    }

    /**
     * Print Path segments as a java double[][].
     *
     * Rather than building path data at startup, it can be generated as Java code, saving a bit of time at startup.
     *
     * @param out - where to write the output
     * @param data - path definition as a List<double[]>
     * @throws IOException if the Writer fails to write
     */
    public static void printPathDataAsJava(Writer out, List<double[]> data) throws IOException {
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

    /**
     * Build a Pedro Path from a sequence of segments defined as a List<double[]>.
     * @param data - path definition as a List<double[]>, one PedroPathType segment per entry; must not be null or empty
     * @return the Pedro Path
     */
    public static Path buildPath(List<double[]> data) {
        if (data == null || data.isEmpty()) {
            throw new IllegalArgumentException("Path data must not be null or empty.");
        }

        double[][] pathMatrix = toArray(data);
        Path[]     paths      = Arrays.stream(pathMatrix)
            .map(segmentData -> PedroPathType.fromValue(segmentData[0]).create(segmentData))
            .toArray(Path[]::new);

        return Paths.path(paths);
    }
} // class PedroPathUtils
