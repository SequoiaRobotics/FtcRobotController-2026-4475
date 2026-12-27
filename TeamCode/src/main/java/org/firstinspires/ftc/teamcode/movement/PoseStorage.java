package org.firstinspires.ftc.teamcode.movement;

import com.pedropathing.math.Pose;

// PoseStorage is a stub until the real code is added to the repository.
public class PoseStorage {

    public static void clear() {}

    public static void save(Pose pose, HiveTargets.Alliance alliance) {
        PoseStorage.pose = pose;
    }

    public static Pose get() {
        return pose;
    }

    public static Object ageSeconds() {
        return 0;
    }

    public static HiveTargets.Alliance getAlliance() {
        return HiveTargets.Alliance.RED;
    }

    private static Pose pose = null;
}
