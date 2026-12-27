package org.firstinspires.ftc.teamcode.movement;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

public final class PoseStorage {
    private static Pose savedPose;
    private static HiveTargets.Alliance savedAlliance;
    private static long savedAtNanos;

    private PoseStorage() { }

    public static void save(Pose pose, HiveTargets.Alliance alliance) {
        save(pose);
        if (pose != null) savedAlliance = alliance;
    }

    public static HiveTargets.Alliance getAlliance() { return savedAlliance; }

    public static void save(Pose pose) {
        if (pose == null) return;
        savedAlliance = null;
        savedPose = PoseFactory.degrees().of(
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        savedAtNanos = System.nanoTime();
    }

    public static Pose get() {
        return savedPose;
    }

    public static double ageSeconds() {
        return savedPose == null ? 0.0
                : (System.nanoTime() - savedAtNanos) / 1e9;
    }

    public static void clear() {
        savedPose = null;
        savedAlliance = null;
        savedAtNanos = 0;
    }
}
