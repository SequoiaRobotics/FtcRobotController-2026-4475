package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import java.util.List;
import java.util.Locale;

public class HiveOrientationDetector {
    public enum HiveSide { AUDIENCE_UP, SCORING_UP, UNKNOWN }
    private final String alliancePrefix;
    private final double cameraHeight;
    private final double heightFromX, heightFromY, heightFromZ;
    private HiveSide currentOrientation = HiveSide.UNKNOWN;
    private AprilTagClusterDetection stableCluster;
    private static final double STABLE_HIVE_HEIGHT = 59.5;
    private static final double HEIGHT_TOLERANCE = 4.0;

    // Compatibility for callers that have not supplied a mounting height yet.
    public HiveOrientationDetector(AprilTagProcessor processor, boolean redAlliance) {
        this(processor, redAlliance, 0.0);
    }

    public HiveOrientationDetector(AprilTagProcessor processor,
                                   boolean redAlliance, double cameraHeight) {
        this(processor, redAlliance, cameraHeight, -90.0, 0.0);
    }

    // Angles must match CameraSession's setCameraPose values, in degrees.
    // SDK 12's AprilTag builder uses intrinsic ZXZ (not general YPR's ZXY).
    // Yaw does not affect vertical height. Assumes the robot is level.
    public HiveOrientationDetector(AprilTagProcessor processor,
                                   boolean redAlliance, double cameraHeight,
                                   double cameraPitchDegrees, double cameraRollDegrees) {
        this.alliancePrefix = redAlliance ? "RED" : "BLUE";
        this.cameraHeight = cameraHeight;
        double pitch = Math.toRadians(cameraPitchDegrees);
        double roll = Math.toRadians(cameraRollDegrees);
        heightFromX = Math.sin(pitch) * Math.sin(roll);
        heightFromY = Math.cos(pitch);
        heightFromZ = -Math.sin(pitch) * Math.cos(roll);
    }

    public double getHiveHeight(double cameraX, double cameraY, double cameraZ) {
        // ftcPose is camera-relative: right, forward, up. Rotate into robot up.
        return cameraHeight + heightFromX * cameraX
                + heightFromY * cameraY + heightFromZ * cameraZ;
    }

    public boolean isAtRestingHeight(double measuredHiveHeight) {
        return Math.abs(measuredHiveHeight - STABLE_HIVE_HEIGHT) <= HEIGHT_TOLERANCE;
    }

    public void update(List<AprilTagDetection> detections) {
        stableCluster = null;
        currentOrientation = HiveSide.UNKNOWN;
        if (detections == null) return;
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.ftcPose == null || cluster.metadata == null
                    || cluster.metadata.name == null) continue;
            String name = cluster.metadata.name.toUpperCase(Locale.ROOT);
            if (!name.startsWith(alliancePrefix + " ")) continue;

            double hiveHeight = getHiveHeight(
                    cluster.ftcPose.x, cluster.ftcPose.y, cluster.ftcPose.z);
            if (!isAtRestingHeight(hiveHeight)) continue;

            stableCluster = cluster;
            // Orientation is reported separately from the height-based eligibility.
            if (name.contains("AUDIENCE")) currentOrientation = HiveSide.AUDIENCE_UP;
            else if (name.contains("SCORING")) currentOrientation = HiveSide.SCORING_UP;
            return;
        }
    }

    public HiveSide getOrientation() { return currentOrientation; }
    public boolean isAudienceUp() { return currentOrientation == HiveSide.AUDIENCE_UP; }
    public boolean isScoringUp() { return currentOrientation == HiveSide.SCORING_UP; }
    public boolean hasValidObservation() { return stableCluster != null; }
    public AprilTagClusterDetection getStableCluster() { return stableCluster; }
}
