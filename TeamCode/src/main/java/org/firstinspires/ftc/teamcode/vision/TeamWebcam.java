package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * What the webcam sees. It uses the processor {@link AprilTagDashboardOpMode} is already running
 * and does not open a camera of its own.
 */
public class TeamWebcam {
    private AprilTagProcessor aprilTagProcessor;
    private Telemetry telemetry;
    private List<AprilTagDetection> detectedTags = new ArrayList<>();

    /** Camera position on the robot, in {@link WebcamConstants} units. */
    public static Position cameraPosition() {
        return new Position(
                WebcamConstants.DISTANCE_UNIT,
                WebcamConstants.X,
                WebcamConstants.Y,
                WebcamConstants.Z,
                WebcamConstants.ACQUISITION_TIME
        );
    }

    /** Camera aim on the robot, from {@link WebcamConstants}. */
    public static YawPitchRollAngles cameraAngles() {
        return new YawPitchRollAngles(
                WebcamConstants.ANGLE_UNIT,
                WebcamConstants.YAW,
                WebcamConstants.PITCH,
                WebcamConstants.ROLL,
                WebcamConstants.ACQUISITION_TIME
        );
    }

    /** Call again whenever the processor is rebuilt. */
    public void bind(AprilTagProcessor processor, Telemetry telemetry) {
        this.aprilTagProcessor = processor;
        this.telemetry = telemetry;
        this.detectedTags = new ArrayList<>();
    }

    public AprilTagProcessor processor() {
        return aprilTagProcessor;
    }

    /** Call every loop. */
    public void update() {
        if (aprilTagProcessor == null) {
            this.detectedTags = new ArrayList<>();
            return;
        }
        List<AprilTagDetection> fresh = aprilTagProcessor.getDetections();
        this.detectedTags = fresh == null ? new ArrayList<>() : new ArrayList<>(fresh);
    }

    /** Last frame's detections. Never null. */
    public List<AprilTagDetection> getDetections() {
        return detectedTags;
    }

    public boolean canSeeTag() {
        return !detectedTags.isEmpty();
    }

    public void debug(AprilTagDetection detection) {
        if (detection == null || telemetry == null) {
            return;
        }
        if (detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection det = (AprilTagSingleDetection) detection;
            if (det.ftcPose != null) {
                telemetry.addData(
                        "", String.format("\n==== (ID %d) %s", det.id, det.metadata != null ? det.metadata.name : "Tag")
                );
                telemetry.addData(
                        "", String.format("XYZ %6.1f %6.1f %6.1f  (inch)", det.ftcPose.x, det.ftcPose.y, det.ftcPose.z)
                );
                telemetry.addData(
                        "",
                        String.format("PRY %6.1f %6.1f %6.1f  (deg)", det.ftcPose.pitch, det.ftcPose.roll, det.ftcPose.yaw)
                );
                telemetry.addData(
                        "",
                        String.format(
                                "RBE %6.1f %6.1f %6.1f  (inch, deg, deg)", det.ftcPose.range, det.ftcPose.bearing,
                                det.ftcPose.elevation
                        )
                );
            } else {
                telemetry.addData("", String.format("\n==== (ID %d) Unknown", det.id));
                telemetry.addData("", String.format("Center %6.0f %6.0f   (pixels)", det.center.x, det.center.y));
            }
        }
    }

    /** Only lets go of the processor. The OpMode closes the portal. */
    public void stop() {
        aprilTagProcessor = null;
        detectedTags = new ArrayList<>();
        telemetry = null;
    }
}