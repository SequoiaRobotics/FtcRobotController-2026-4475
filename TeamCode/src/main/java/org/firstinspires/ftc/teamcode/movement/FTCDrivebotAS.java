package org.firstinspires.ftc.teamcode.movement;

import android.util.Size;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.localization.CameraSession;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.TurretStationary;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.TurretLocking;

import java.util.List;

import static com.pedropathing.api.Paths.line;

@TeleOp(name = "FTCDrivebotAS")
public class FTCDrivebotAS extends LinearOpMode {

    // Set false if only Webcam 1 is connected.
    private static final boolean USE_SECOND_CAMERA = false;
    private static final boolean USE_VISION = false;
    Intake intake;
    TurretStationary turret;

    // Preset pose cycling for TeleOp testing only. Customize custom pose as needed.
    private final PoseFactory p = PoseFactory.degrees();

    private final Pose[] presetPoses = {
            p.of(58, 7.75, 90),
            p.of(58, 136.25, 270),
            p.of(86, 7.75, 90),
            p.of(86, 136.25, 270),
            p.of(0, 0, 0)
    };

    private final String[] presetNames = {
            "Red Bottom",
            "Red Top",
            "Blue Bottom",
            "Blue Top",
            "Custom Test Pose"
    };

    private int selectedPoseIndex = 0;
    private boolean previousUp = false;
    private boolean previousDown = false;
    private Pose selectedPose;
    private HiveTargets.Alliance selectedAlliance;
    private HiveTargets.Hive aimedHive;
    private boolean savedPoseConfirmed = false;


    // Pedro follower
    private Follower follower;

    private enum DriveMode { MANUAL, AUTOMATIC }
    private DriveMode driveMode = DriveMode.MANUAL;
    private static final double DRIVE_DEADBAND = 0.08;
    private static final double TEST_DISTANCE_INCHES = 24.0;

    // Fixed Pedro field direction for pushing the left stick UP.
    // 90 = +Y, 0 = +X, 180 = -X, 270 = -Y.
    private static final double DRIVER_FORWARD_HEADING_DEGREES = 0.0;
    private boolean previousAutoBumper = false;

    // Gamepad 1 L1 starts a robot-forward 24-inch test path.
    // Gamepad 1 R1 or moving a drive stick cancels it.
    private void updateDrive() {
        double forward = -gamepad1.left_stick_y;
        double left = -gamepad1.left_stick_x;
        double counterclockwise = -gamepad1.right_stick_x;

        boolean stickMoved = Math.abs(forward) > DRIVE_DEADBAND
                || Math.abs(left) > DRIVE_DEADBAND
                || Math.abs(counterclockwise) > DRIVE_DEADBAND;
        boolean startRequested = gamepad1.left_bumper && !previousAutoBumper;
        previousAutoBumper = gamepad1.left_bumper;
        boolean cancelRequested = gamepad1.right_bumper;

        if (cancelRequested || stickMoved) {
            driveMode = DriveMode.MANUAL;
        } else if (driveMode == DriveMode.AUTOMATIC && !follower.isBusy()) {
            driveMode = DriveMode.MANUAL;
        }

        if (startRequested && !cancelRequested && !stickMoved
                && driveMode == DriveMode.MANUAL) {
            Pose start = follower.pose();
            double heading = start.heading();
            Pose destination = p.of(
                    start.x() + TEST_DISTANCE_INCHES * Math.cos(heading),
                    start.y() + TEST_DISTANCE_INCHES * Math.sin(heading),
                    Math.toDegrees(heading));
            follower.follow(line(start, destination).constant(start));
            driveMode = DriveMode.AUTOMATIC;
        }

        if (driveMode == DriveMode.MANUAL) {
            // Shape inputs in the fixed driver frame before rotating them.
            double driverForward = softenDriveInput(forward);
            double driverLeft = softenDriveInput(left);
            double relativeHeading = follower.pose().heading()
                    - Math.toRadians(DRIVER_FORWARD_HEADING_DEGREES);

            // Rotate the driver's translation command into robot coordinates.
            double robotForward = driverForward * Math.cos(relativeHeading)
                    + driverLeft * Math.sin(relativeHeading);
            double robotLeft = -driverForward * Math.sin(relativeHeading)
                    + driverLeft * Math.cos(relativeHeading);

            follower.manual(robotForward, robotLeft,
                    softenDriveInput(counterclockwise));
        }
        follower.update();
    }

    private double softenDriveInput(double value) {
        if (Math.abs(value) <= DRIVE_DEADBAND) {
            return 0.0;
        }
        return Math.copySign(value * value, value);
    }

    // Intake (and currently disabled indexer) direction
    int intakeDirection = 0; // 0 = OFF, 1 = ON, -1 = REVERSE
    private int indexerDirection = 0; // 0 OFF, 1 FORWARD, -1 REVERSE
    boolean turretOn = false;
    boolean blockerOpen = false;

    // True if using a rotating turret, false otherwise.
    private static final boolean TURRET_CAN_ROTATE = false;


    // Telemetry for tag visibility, and relative offsets.
    private void addCameraTelemetry(CameraSession camera) {
        if (camera == null) {
            return;
        }

        String prefix = camera.name + " / ";
        telemetry.addData(prefix + "state", camera.portal.getCameraState());
        telemetry.addData(prefix + "FPS", "%.1f", camera.portal.getFps());

        List<AprilTagDetection> detections = camera.processor.getDetections();
        telemetry.addData(prefix + "detections", detections.size());

        int index = 0;
        for (AprilTagDetection detection : detections) {
            index++;

            if (!(detection instanceof AprilTagClusterDetection)) {
                telemetry.addData(prefix + "detection " + index,
                        "Standalone tag (not displayed by cluster telemetry)");
                continue;
            }

            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            String label = cluster.metadata != null
                    ? cluster.metadata.name
                    : "Unnamed cluster";
            String target = prefix + index + " " + label + " / ";

            telemetry.addData(target + "tags visible", "%d%%", cluster.percentClusterFound);

            if (cluster.ftcPose == null) {
                telemetry.addData(target + "pose", "Unavailable");
                continue;
            }

            // These are camera-relative detections, NOT Pedro field coordinates.
            telemetry.addData(target + "camera XYZ (in)", "%.1f, %.1f, %.1f",
                    cluster.ftcPose.x, cluster.ftcPose.y, cluster.ftcPose.z);
            telemetry.addData(target + "pitch/roll/yaw (deg)", "%.1f, %.1f, %.1f",
                    cluster.ftcPose.pitch, cluster.ftcPose.roll, cluster.ftcPose.yaw);
        }
    }

    // Close vision portal
    private void closeCamera(CameraSession camera) {
        if (camera != null && camera.portal != null) {
            camera.portal.close();
        }
    }

    // Pose selection telemetry
    private void updatePoseSelection() {
        if (gamepad1.dpad_left) selectedAlliance = HiveTargets.Alliance.RED;
        if (gamepad1.dpad_right) selectedAlliance = HiveTargets.Alliance.BLUE;
        telemetry.addData("Alliance", selectedAlliance == null ? "SELECT ALLIANCE" : selectedAlliance);
        telemetry.addLine("D-pad Left: Red alliance; Right: Blue alliance");

        int previousPoseIndex = selectedPoseIndex;
        boolean confirmSavedPose = gamepad1.crossWasPressed();
        boolean up = gamepad1.dpad_up;
        boolean down = gamepad1.dpad_down;

        int optionCount = presetPoses.length + 1;

        if (up && !previousUp) {
            selectedPoseIndex =
                    (selectedPoseIndex + 1) % optionCount;
        }

        if (down && !previousDown) {
            selectedPoseIndex =
                    (selectedPoseIndex - 1 + optionCount)
                            % optionCount;
        }

        if (selectedPoseIndex != previousPoseIndex) {
            savedPoseConfirmed = false;
        }
        previousUp = up;
        previousDown = down;


        if (selectedPoseIndex == 0) {
            telemetry.addData("Pose Source", "Saved Auto Pose");
            selectedPose = PoseStorage.get();
            if (selectedPose != null) {
                if (confirmSavedPose) savedPoseConfirmed = true;
                telemetry.addData("Saved pose age (seconds)", "%.1f", PoseStorage.ageSeconds());
                telemetry.addData("Saved pose confirmed", savedPoseConfirmed);
                telemetry.addLine("Driver Cross: confirm robot is still at saved pose");
                telemetry.addLine("If moved, select a preset and place robot to match it.");
            }
        } else {
            telemetry.addData("Pose Source",
                    presetNames[selectedPoseIndex - 1]);

            selectedPose = presetPoses[selectedPoseIndex - 1];
        }

        if (selectedPose != null) {
            telemetry.addData("Starting X", selectedPose.x());
            telemetry.addData("Starting Y", selectedPose.y());
            telemetry.addData("Starting Heading",
                    Math.toDegrees(selectedPose.heading()));
        } else {
            telemetry.addLine("No saved autonomous pose!");
        }

        telemetry.addLine("D-pad Up/Down: Select starting pose");
        telemetry.addData("Stick-up field heading (deg)",
                DRIVER_FORWARD_HEADING_DEGREES);
    }

    private void updateTurretReference() {
        if (!(turret instanceof TurretLocking)) return;
        TurretLocking rotating = (TurretLocking) turret;
        if (gamepad1.squareWasPressed()) rotating.confirmForwardZero();
        if (gamepad1.triangleWasPressed()) rotating.confirmSavedReference();
        telemetry.addLine("INIT only: Square = turret aligned forward; Triangle = reuse encoder zero");
        telemetry.addLine("After hub restart/reset: physically align forward and use Square");
        telemetry.addData("Turret reference confirmed", rotating.isReferenced());
        telemetry.addData("Saved turret zero available", rotating.hasSavedReference());
        telemetry.addData("Turret angle", rotating.getCurrentAngle());
    }

    @Override
    public void runOpMode() {
        // Pedro creates and controls all four drivetrain motors.
        follower = Constants.create(hardwareMap);
        selectedAlliance = PoseStorage.getAlliance();

        CameraSession camera1 = null;
        CameraSession camera2 = null;

        intake = new Intake(hardwareMap);
        // turretStationary = new TurretStationary(hardwareMap);
        if (TURRET_CAN_ROTATE) {
            turret = new TurretLocking(hardwareMap);
        } else {
            turret = new TurretStationary(hardwareMap);
        }

        try {
            // TODO: Camera mounting values are placeholders:
            // right, forward, up (inches), yaw, pitch, roll (degrees).
            if (USE_VISION) {
                camera1 = CameraSession.initializeCamera(
                        hardwareMap, "Webcam 1", new Size(640, 480),
                        9, 9, 5,
                        0, -45, 90
                );


                if (USE_SECOND_CAMERA) {
                    camera2 = CameraSession.initializeCamera(
                            hardwareMap, "Webcam 2", new Size(640, 480),
                            -9, 9, 5,
                            0, -90, 0
                    );
                }
            }

            // Show vision diagnostics before pressing Start.
            while (opModeInInit()) {
                updatePoseSelection();
                updateTurretReference();

                addCameraTelemetry(camera1);
                addCameraTelemetry(camera2);

                telemetry.update();
                sleep(50);
            }

            waitForStart();
            if (isStopRequested()) {
                return;
            }

            if (selectedPose == null) {
                telemetry.addLine("No valid starting pose selected!");
                telemetry.update();
                return;
            }

            if (selectedPoseIndex == 0 && !savedPoseConfirmed) {
                telemetry.addLine("Saved pose needs confirmation during INIT. Stop and reinitialize.");
                telemetry.update();
                return;
            }

            if (turret instanceof TurretLocking
                    && !((TurretLocking) turret).isReferenced()) {
                telemetry.addLine("Confirm turret zero during INIT, then restart.");
                telemetry.update();
                return;
            }

            if (selectedAlliance == null) {
                telemetry.addLine("Choose alliance during INIT, then restart.");
                telemetry.update();
                return;
            }
            follower.setPose(selectedPose);
            // Consume the handoff so a later TeleOp cannot reuse an old auto pose.
            PoseStorage.clear();
            driveMode = DriveMode.MANUAL;
            previousAutoBumper = gamepad1.left_bumper;
            follower.manual(0, 0, 0);

            while (opModeIsActive()) {
                updateDrive();
                Pose currentPose = follower.pose();

                // Turret update
                if (TURRET_CAN_ROTATE) {
                    // Locking turret update
                    TurretLocking turretLocking = (TurretLocking) turret;
                    aimedHive = HiveTargets.nearest(selectedAlliance,
                            currentPose.x(), currentPose.y(), aimedHive);
                    turretLocking.setFieldTarget(aimedHive.x, aimedHive.y);
                    turretLocking.update(currentPose);
                    telemetry.addData("Aiming at", aimedHive);
                    telemetry.addData("Turret target (deg)", turretLocking.getTargetAngle());
                    telemetry.addData("Turret target limited", turretLocking.isTargetLimited());
                }
                turret.updateFlywheelState();


                // ============== INTAKE CONTROLS ============== //

                // Triangle: Forward intake (GAMEPAD 1)
                if (gamepad1.triangleWasPressed()) {
                    intakeDirection = (intakeDirection == 1) ? 0 : 1;
                }

                // Cross: Reverse intake (GAMEPAD 1)
                if (gamepad1.crossWasPressed()) {
                    intakeDirection = (intakeDirection == -1) ? 0 : -1;
                }

                if (intakeDirection == 1) {
                    intake.start();
                } else if (intakeDirection == -1) {
                    intake.reverse();
                } else {
                    intake.stop();
                }



                // ============== FLYWHEEL CONTROLS ============== //
                /*
                Make 2 buttons for indexing, one for normal speed during intake and another 
                slower one for while balls are being shot so flywheel can regain speed after every shot ball,
                then also decrease flywheel speed overall
                */
                // Square: Toggle flywheel (GAMEPAD 1)
                if (gamepad1.squareWasPressed()) {
                    turretOn = !turretOn;
                }

                if (turretOn) {
                    turret.startFlyWheel();
                } else {
                    turret.stopFlyWheel();
                }

                // Circle: Toggle artifact blocker
                if (gamepad1.circleWasPressed()) {
                    blockerOpen = !blockerOpen;
                }
//****************************************** EDIT OPENBLOCKER FUNCTION TO DEFAULT AT 45 DEG, FULLY BLOCKING *******************************
                if (blockerOpen) {
                    turret.openBlocker();
                } else {
                    turret.closeBlocker();
                }

                // Read camera detections for telemetry only.
                // Camera telemetry reports detections.
                addCameraTelemetry(camera1);
                addCameraTelemetry(camera2);
                telemetry.addData("Drive Mode", driveMode);
                telemetry.addLine("Driver L1: 24-inch robot-forward path");
                telemetry.addLine("Driver R1 or drive sticks: manual control");
                telemetry.update();

                sleep(20);
            }
        } finally {
            try {
                if (follower != null) {
                    follower.stop();
                    // stop() changes follower state; this immediately stops its drivetrain.
                    follower.drivetrain.stop();
                }

                if (intake != null) {
                    intake.stop();
                }

                if (turret != null) {
                    turret.stop();
                }


            } finally {
                try {
                    closeCamera(camera2);
                } finally {
                    closeCamera(camera1);
                }
            }
        }
    }
}



