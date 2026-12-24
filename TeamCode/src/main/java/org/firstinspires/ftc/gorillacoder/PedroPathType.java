package org.firstinspires.ftc.gorillacoder;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import java.util.Arrays;
import java.util.Map;
import java.util.stream.Collectors;
import java.util.stream.IntStream;

public enum PedroPathType {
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
    private static final Map<Double, PedroPathType> BY_VALUE = Arrays.stream(values())
        .collect(Collectors.toMap(type -> type.value, type -> type));

    private PedroPathType(double value) {
        this.value = value;
    }

    public static PedroPathType fromValue(double value) {
        PedroPathType type = BY_VALUE.get(value);
        if (type == null) {
            throw new IllegalArgumentException("Unknown PedroPathType value: " + value);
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
        // Index 0 holds the PedroPathType value; remaining entries must be complete (x, y) pairs.
        int poseTotal = (segmentData.length - 1) / 2;
        if (poseTotal * 2 != segmentData.length - 1) {
            throw new IllegalArgumentException(
                "Segment point data length must be a multiple of 2 after type header, got length: " + segmentData.length
            );
        }
        return IntStream.range(0, poseTotal)
            .mapToObj(poseIndex -> {
                int offset = 1 + poseIndex * 2;
                return new Pose(segmentData[offset], segmentData[offset + 1]);
            })
            .toArray(Pose[]::new);
    }
} // enum PedroPathType
