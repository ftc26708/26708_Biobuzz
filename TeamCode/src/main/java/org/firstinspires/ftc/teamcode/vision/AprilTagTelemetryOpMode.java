package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;

import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.List;
import java.util.Locale;

/**
 * A quick webcam check with no dashboard. Run this first to see that the camera streams and finds
 * tags. Needs FTC SDK 12.0 or newer.
 */
@TeleOp(name = "AprilTag Telemetry (Webcam)", group = "Vision")
public class AprilTagTelemetryOpMode extends OpMode {

    private static final String CAM_NAME = "Webcam 1";

    /** Set this if the webcam is upside down. */
    private static final boolean FLIP_UPSIDE_DOWN = false;

    private AprilTagProcessor aprilTag;
    private VisionPortal portal;
    private String cameraUsedName = CAM_NAME;
    private boolean controlsTried = false;
    private String expText = "not tried yet";
    private String focusText = "not tried yet";

    @Override
    public void init() {
        aprilTag = new AprilTagProcessor.Builder()
                .setDrawAxes(false)
                .setDrawCubeProjection(false)
                .setDrawTagOutline(true)
                .setDrawTagID(true)
                .build();
        AprilTagConfig flipConfig = new AprilTagConfig();
        flipConfig.flipUpsideDown = FLIP_UPSIDE_DOWN;
        // Find the camera the same way the dashboard does.
        WebcamName webcam = AprilTagDashboardOpMode.resolveWebcam(hardwareMap, CAM_NAME);
        if (webcam == null) {
            throw new IllegalStateException("no USB webcam in the Driver Station config"
                    + " (looked for '" + CAM_NAME + "') - add the webcam in the RC config");
        }
        cameraUsedName = webcam.getDeviceName();
        aprilTag.setDecimation(1f);
        portal = new VisionPortal.Builder()
                .setCamera(webcam)
                .setCameraResolution(new Size(640, 480))
                // Arducam global shutter cameras give a black picture at 640x480 in YUY2.
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(new UpsideDownFlipProcessor(flipConfig))
                .addProcessor(aprilTag)
                .build();
    }

    @Override
    public void loop() {
        try {
            loopOnce();
        } catch (Throwable e) {
            // Show it and keep running.
            telemetry.addLine("loop failed - " + e);
        }
    }

    /** Turns on auto exposure and continuous focus once, and keeps what the camera said. */
    private void tryControlsOnce() {
        if (controlsTried || portal == null) {
            return;
        }
        try {
            if (portal.getCameraState() != VisionPortal.CameraState.STREAMING) {
                return;
            }
        } catch (Throwable e) {
            return;
        }
        controlsTried = true;
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (exposure != null && exposure.isExposureSupported()) {
                expText = "refused all auto modes";
                for (ExposureControl.Mode m : new ExposureControl.Mode[]{
                        ExposureControl.Mode.Auto, ExposureControl.Mode.ContinuousAuto,
                        ExposureControl.Mode.AperturePriority,
                        ExposureControl.Mode.ShutterPriority}) {
                    if (exposure.isModeSupported(m) && exposure.setMode(m)) {
                        expText = m.name();
                        break;
                    }
                }
                try {
                    expText += " (now " + exposure.getMode() + ")";
                } catch (Throwable ignored) {
                }
            } else {
                expText = "not supported by this camera";
            }
        } catch (Throwable e) {
            expText = "failed: " + e;
        }
        try {
            FocusControl focus = portal.getCameraControl(FocusControl.class);
            if (focus != null) {
                focusText = "refused ContinuousAuto/Auto (fixed-focus lens?)";
                for (FocusControl.Mode m : new FocusControl.Mode[]{
                        FocusControl.Mode.ContinuousAuto, FocusControl.Mode.Auto}) {
                    if (focus.isModeSupported(m) && focus.setMode(m)) {
                        focusText = m.name();
                        break;
                    }
                }
                try {
                    focusText += " (now " + focus.getMode() + ")";
                } catch (Throwable ignored) {
                }
            } else {
                focusText = "not supported by this camera";
            }
        } catch (Throwable e) {
            focusText = "failed: " + e;
        }
    }

    private void loopOnce() {
        tryControlsOnce();
        List<AprilTagDetection> detections = aprilTag.getDetections();

        telemetry.addData("cam", portal.getCameraState().name());
        telemetry.addData("camera", cameraUsedName);
        telemetry.addData("fps", "%.1f", portal.getFps());
        telemetry.addData("res/fmt", "640x480 MJPEG");
        telemetry.addData("exp mode", expText);
        telemetry.addData("focus", focusText);
        telemetry.addData("detections", detections.size());

        for (AprilTagDetection detection : detections) {
            telemetry.addLine("");

            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                telemetry.addLine(String.format(Locale.US, "==== CLUSTER %s IDs %s (%d%% visible)",
                        cluster.metadata == null ? "?" : cluster.metadata.name,
                        AprilTagDashboardOpMode.clusterMemberIds(cluster.metadata),
                        cluster.percentClusterFound));
            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                if (single.metadata != null) {
                    telemetry.addLine(String.format(Locale.US, "==== (ID %d) %s",
                            single.id, single.metadata.name));
                } else {
                    telemetry.addLine(String.format(Locale.US, "==== (ID %d) no metadata", single.id));
                }
            }

            // No pose for this one.
            if (detection.ftcPose == null) {
                telemetry.addLine("no pose for this tag (poseless detection)");
                continue;
            }
            telemetry.addLine(String.format(Locale.US, "XYZ %6.1f %6.1f %6.1f  (inch)",
                    detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
            telemetry.addLine(String.format(Locale.US, "PRY %6.1f %6.1f %6.1f  (deg)",
                    detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
            telemetry.addLine(String.format(Locale.US, "RBE %6.1f %6.1f %6.1f  (inch, deg, deg)",
                    detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));

            if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection single = (AprilTagSingleDetection) detection;
                telemetry.addLine(String.format(Locale.US, "hamming %d  margin %.1f",
                        single.hamming, single.decisionMargin));
            }
        }
    }

    @Override
    public void stop() {
        if (portal != null) {
            portal.close();
            portal = null;
        }
    }
}