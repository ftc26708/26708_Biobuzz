package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;

import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/** Turns webcam or Limelight detections into what {@link HiveRelocalizer} wants. */
public final class HiveSightings {

    private HiveSightings() {
    }

    /**
     * Hive tags from an SDK webcam. The processor has to use
     * {@link AprilTagDashboardOpMode#perTagLibrary()}, or the SDK merges each cell into one
     * detection and there are no single tags to use.
     */
    public static List<HiveRelocalizer.Sighting> fromWebcam(List<AprilTagDetection> detections) {
        List<HiveRelocalizer.Sighting> out = new ArrayList<>();
        for (AprilTagSingleDetection d : hiveTags(detections)) {
            // SDK axes: x right, y forward, z up.
            out.add(new HiveRelocalizer.Sighting(d.id, inches(d, d.ftcPose.y),
                    -inches(d, d.ftcPose.x), inches(d, d.ftcPose.z)));
        }
        return out;
    }

    /** Hive tags that came through {@link LimelightBridge#toDetections}. */
    public static List<HiveRelocalizer.Sighting> fromLimelight(List<AprilTagDetection> detections) {
        List<HiveRelocalizer.Sighting> out = new ArrayList<>();
        for (AprilTagSingleDetection d : hiveTags(detections)) {
            // Limelight axes: x right, y down, z forward.
            out.add(new HiveRelocalizer.Sighting(d.id, inches(d, d.ftcPose.z),
                    -inches(d, d.ftcPose.x), -inches(d, d.ftcPose.y)));
        }
        return out;
    }

    /** When the webcam took the picture, on the System.nanoTime() clock. */
    public static long captureNanos(List<AprilTagDetection> detections) {
        long t = 0;
        for (AprilTagDetection d : detections) {
            t = Math.max(t, d.frameAcquisitionNanoTime);
        }
        return t == 0 ? System.nanoTime() : t;
    }

    /**
     * When the Limelight took the picture, on the System.nanoTime() clock. Its own timestamp is
     * the arrival time in wall clock milliseconds, so work back from its age instead.
     */
    public static long captureNanos(LLResult result) {
        double ageMs = Math.max(0, result.getStaleness()) + result.getCaptureLatency()
                + result.getTargetingLatency() + result.getParseLatency();
        return System.nanoTime() - (long) (ageMs * 1e6);
    }

    private static List<AprilTagSingleDetection> hiveTags(List<AprilTagDetection> detections) {
        List<AprilTagSingleDetection> out = new ArrayList<>();
        for (AprilTagDetection d : detections) {
            if (d instanceof AprilTagSingleDetection && d.ftcPose != null
                    && HiveField.isHiveTag(((AprilTagSingleDetection) d).id)) {
                out.add((AprilTagSingleDetection) d);
            }
        }
        return out;
    }

    private static double inches(AprilTagDetection d, double v) {
        return d.distanceUnit == null ? v : d.distanceUnit.toInches(v);
    }
}