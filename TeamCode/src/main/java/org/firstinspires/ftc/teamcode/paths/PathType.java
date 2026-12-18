package org.firstinspires.ftc.teamcode.paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.Arrays;
import java.util.Map;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

public enum PathType {
    LINE(0.0) {
        @Override
        public Path create(double[] segmentData) {
            Pose[] poses = posesFromData(segmentData);
            if (poses.length != 2) {
                throw new IllegalArgumentException(
                    "LINE segment requires exactly 2 poses, got: " + poses.length
                );
            }
            return Paths.line(poses[0], poses[1]);
        }
    },
    BEZIER(1.0) {
        @Override
        public Path create(double[] segmentData) {
            Pose[] poses = posesFromData(segmentData);
            if (poses.length < 3) {
                throw new IllegalArgumentException(
                    "BEZIER segment requires at least 3 poses, got: " + poses.length
                );
            }
            return Paths.curve(poses);
        }
    },
    THROUGH(2.0) {
        @Override
        public Path create(double[] segmentData) {
            Pose[] poses = posesFromData(segmentData);
            if (poses.length < 3) {
                throw new IllegalArgumentException(
                    "THROUGH segment requires at least 3 poses, got: " + poses.length
                );
            }
            return Paths.through(poses);
        }
    };

    public final double               value;
    private static final Map<Double, PathType> BY_VALUE = Arrays.stream(values())
        .collect(Collectors.toMap(type -> type.value, type -> type));

    private PathType(double value) {
        this.value = value;
    }

    public static PathType fromValue(double value) {
        PathType type = BY_VALUE.get(value);
        if (type == null) {
            throw new IllegalArgumentException("Unknown PathType value: " + value);
        }
        return type;
    }

    public abstract Path create(double[] segmentData);

    private static Pose[] posesFromData(double[] segmentData) {
        if (segmentData == null) {
            throw new IllegalArgumentException("Segment data must not be null.");
        }
        if (segmentData.length < 1) {
            throw new IllegalArgumentException("Segment data must include a leading path type.");
        }
        // Index 0 holds the PathType value; remaining entries must be complete (x, y, heading) triples.
        int poseTotal = (segmentData.length - 1) / 3;
        if (poseTotal * 3 != segmentData.length - 1) {
            throw new IllegalArgumentException(
                "Segment pose data length must be a multiple of 3 after type header, got length: " + segmentData.length
            );
        }
        return IntStream.range(0, poseTotal)
            .mapToObj(poseIndex -> {
                int offset = 1 + poseIndex * 3;
                return new Pose(segmentData[offset], segmentData[offset + 1], segmentData[offset + 2]);
            })
            .toArray(Pose[]::new);
    }
} // enum PathType
