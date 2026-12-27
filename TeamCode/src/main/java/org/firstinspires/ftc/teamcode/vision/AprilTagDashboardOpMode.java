package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLStatus;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;

import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.FocusControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMemberMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagMetadata;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.lang.reflect.Field;
import java.net.HttpURLConnection;
import java.util.List;
import java.util.Locale;
import java.util.concurrent.TimeUnit;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/**
 * AprilTag detection with a live tuning dashboard, for a USB webcam or a
 * Limelight 3A.
 *
 * <p>
 * Open the address printed in the Driver Station telemetry from a laptop on the
 * robot's network, or use {@code adb reverse tcp:8080 tcp:8080} over USB. The
 * dashboard serves detections as JSON and changes exposure, gain, decimation,
 * pose solver, resolution and the targeting rules without a redeploy. If port
 * 8080 is taken, the next free port is used.
 *
 * <p>
 * Requires FTC SDK 12.0 or newer (AprilTag clusters).
 */
@TeleOp(name = "AprilTag Dashboard", group = "Vision")
public class AprilTagDashboardOpMode extends OpMode implements AprilTagDashboardServer.Backend {

    private AprilTagConfig config;
    private AprilTagProcessor aprilTag;
    private TeamWebcam webcam;
    private static final String IMU_NAME = "imu";
    /** A Limelight result older than this is a camera that stopped answering. */
    private static final long LIMELIGHT_STALE_MS = 250;
    private IMU imu;
    private HiveRelocalizer reloc;
    /** The camera mount {@link #reloc} was built with, to notice when the dashboard changes it. */
    private String relocMount = "";
    private UpsideDownFlipProcessor flipProcessor;
    private MjpegFrameGrabber frameGrabber;
    private VisionPortal portal;
    /**
     * Non-null while the Limelight is the source. It is polled directly, with no
     * VisionPortal.
     */
    private Limelight3A limelight;
    private String lastCameraMode = AprilTagConfig.MODE_WEBCAM;
    private int lastPollHzApplied = -1;
    /** Pipeline slot last sent to the Limelight, MIN_VALUE before the first one. */
    private int lastPipelineApplied = Integer.MIN_VALUE;
    /** One pipeline correction a second at most, each one is an HTTP call. */
    private long lastPipelineSwitchNanos;
    private static final long PIPELINE_RETRY_NANOS = 1_000_000_000L;
    /** Telemetry clears itself every update, so this line is added again each loop. */
    private String dashboardLine = "";
    private AprilTagDashboardServer server;
    private List<AprilTagDetection> latestDetections = java.util.Collections.emptyList();

    private volatile String latestState = "{\"camState\":\"INIT\",\"detections\":[],\"config\":null}";
    private volatile String lastError = "";
    /** Outcome of the last "push tag size" press, shown on the dashboard. */
    private volatile String llSync = "";
    private LLResult lastLLResult;

    /** The camera that really opened, which may not be the one asked for. */
    private String cameraUsedName = "";
    private long loopMs;
    private long lastLoopNanos;
    private int lastResolution = -1;
    private String lastCameraName = "";
    private boolean lastLiveView = true;
    private boolean pendingCameraApply = true;
    private long lastExposureApplied = Long.MIN_VALUE;
    private int lastGainApplied = Integer.MIN_VALUE;
    private long cachedExpMin = 0;
    private long cachedExpMax = 0;
    private int cachedGainMin = 0;
    private int cachedGainMax = 0;
    private boolean cameraControlsProbed = false;
    private static final ExposureControl.Mode[] AUTO_EXPOSURE_MODES = {
            ExposureControl.Mode.Auto, ExposureControl.Mode.ContinuousAuto,
            ExposureControl.Mode.AperturePriority, ExposureControl.Mode.ShutterPriority};
    /** How long a new portal gets to start streaming before the next format is tried. */
    private static final long STREAM_RETRY_NANOS = 4_000_000_000L;
    private String lastFocusApplied = "";
    private double lastFocusLengthApplied = Double.NaN;
    private boolean expSupported = false;
    private String expModesSupported = "";
    private String expModeActual = "";
    private long expActualUs = -1;
    private boolean gainSupported = false;
    private boolean focusSupported = false;
    private String focusModesSupported = "";
    private String focusModeActual = "";
    private double cachedFocusMin = Double.NaN;
    private double cachedFocusMax = Double.NaN;
    private String cameraControlStatus = "";
    /** Which step of AprilTagConfig.streamLadder(...) the portal is on. */
    private int ladderIndex = 0;
    private boolean ladderExhausted = false;
    private boolean streamingOk = false;
    private long portalBuiltNanos = 0;
    private int activeResolution = 1;
    private int activeStreamFormat = AprilTagConfig.STREAM_MJPEG;
    private int lastStreamFormat = -1;
    private String resUsed = "";
    private String fmtUsed = "";

    @Override
    public void init() {
        config = createConfig();
        lastCameraMode = config.cameraMode;
        if (config.isLimelight()) {
            startLimelight();
        } else {
            aprilTag = createProcessor();
            rebuildPortal();
        }
        // TeamWebcam shares the processor above. A second portal would fight over the camera.
        webcam = new TeamWebcam();
        webcam.bind(aprilTag, telemetry);
        startRelocalizer();

        try {
            server = new AprilTagDashboardServer(this);
            String where = "Dashboard: http://" + AprilTagDashboardServer.firstLanIp()
                    + ":" + server.port();
            if (server.port() != AprilTagDashboardServer.PORT) {
                where += "  (port " + AprilTagDashboardServer.PORT + " was taken - on a Control Hub"
                        + " that is OnBot Java)";
            }
            dashboardLine = where;
            telemetry.addLine(where);
        } catch (IOException e) {
            lastError = "dashboard server failed: " + e;
            telemetry.addLine(lastError);
        }
        if (frameGrabber != null) {
            frameGrabber.setServer(server);
        }
    }

    @Override
    public void init_loop() {
        if (!dashboardLine.isEmpty()) {
            telemetry.addLine(dashboardLine);
        }
        try {
            latestState = buildStateJson();
        } catch (Throwable e) {
            lastError = describeFailure("state", e);
        }
    }

    @Override
    public void loop() {
        try {
            loopOnce();
        } catch (Throwable e) {
            // Throwable on purpose: a wrong SDK version throws NoClassDefFoundError, not an
            // Exception.
            lastError = describeFailure("loop", e);
        }
    }

    /**
     * Turns a failure into one line for the dashboard. Errors often have no message, so say where
     * it was thrown.
     */
    private static String describeFailure(String where, Throwable e) {
        StringBuilder sb = new StringBuilder(where).append(": ").append(e);
        StackTraceElement[] frames = e.getStackTrace();
        for (int i = 0; frames != null && i < frames.length && i < 3; i++) {
            StackTraceElement f = frames[i];
            sb.append(" <- ").append(shortClass(f.getClassName())).append('.').append(f.getMethodName()).append(
                    ':'
            ).append(f.getLineNumber());
        }
        Throwable cause = e.getCause();
        if (cause != null && cause != e) {
            sb.append(" (caused by ").append(cause).append(')');
        }
        return sb.toString();
    }

    private static String shortClass(String className) {
        if (className == null) {
            return "?";
        }
        int dot = className.lastIndexOf('.');
        return dot < 0 ? className : className.substring(dot + 1);
    }

    private void loopOnce() {
        long now = System.nanoTime();
        if (lastLoopNanos != 0) {
            loopMs = (now - lastLoopNanos) / 1_000_000;
        }
        lastLoopNanos = now;

        if (config.consumeDirty()) {
            try {
                applyToVision();
                applyLimelightSettings();
                if (!config.cameraMode.equals(lastCameraMode)) {
                    switchSource();
                }
                if (config.consumePushTagSize()) {
                    syncTagSizeToLimelight(); // one HTTP round trip, made on the loop thread
                }
            } catch (Throwable e) {
                // Keep detecting even if a setting fails. The error shows on the dashboard.
                lastError = describeFailure("apply settings", e);
            }
        }
        // Camera controls only exist once the stream is running.
        if (pendingCameraApply && portal != null) {
            try {
                if (portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
                    applyCameraControls();
                    pendingCameraApply = false;
                }
            } catch (Throwable e) {
                lastError = describeFailure("camera controls", e);
                pendingCameraApply = false;
            }
        }

        try {
            checkStreamLadder();
        } catch (Throwable e) {
            lastError = describeFailure("stream check", e);
        }

        // The Limelight has its own video feed, so show that while it is the source.
        updateStreamRelay();

        latestDetections = fetchDetections();
        try {
            updateRelocalizer(latestDetections);
        } catch (Throwable e) {
            lastError = describeFailure("relocalizer", e);
        }
        keepLimelightPipeline();
        if (frameGrabber != null) {
            frameGrabber.setDetections(latestDetections);
        }
        latestState = buildStateJson();

        if (!dashboardLine.isEmpty()) {
            telemetry.addLine(dashboardLine);
        }
        telemetry.addData("cam", camStateText());
        telemetry.addData("camera", cameraUsedName);
        telemetry.addData("fps", currentFps());
        telemetry.addData("res/fmt", resUsed + " " + fmtUsed);
        if (!config.isLimelight()) {
            telemetry.addData("exp mode", expModeActual + " (want "
                    + (config.exposureUs < 0 ? "auto" : config.exposureUs + "us") + ")");
            telemetry.addData("focus", focusModeActual + " (want " + config.focusMode + ")");
        }
        telemetry.addData("loop ms", loopMs);
        telemetry.addData("tags seen", latestDetections.size());
        if (reloc != null) {
            double[] p = reloc.pose();
            telemetry.addData("field pose", p == null ? "not located yet" : String.format(
                    Locale.US, "x %.1f  y %.1f  heading %.0f", p[0], p[1], Math.toDegrees(p[2])));
            telemetry.addData("reloc", relocStatus());
        }
        AprilTagDetection target = null;
        try {
            target = AprilTagTargeting.bestTarget(latestDetections, config);
            if (target != null) {
                telemetry.addLine("TARGET " + describe(target));
                telemetry.addData(
                        "range (in)",
                        String.format(Locale.US, "%.1f", target.ftcPose.range)
                );
                telemetry.addData(
                        "bearing (deg)",
                        String.format(Locale.US, "%.1f", target.ftcPose.bearing)
                );
            } else {
                telemetry.addLine(
                        "no scorable target - "
                                + AprilTagTargeting.noTargetReason(latestDetections, config)
                );
            }
            for (AprilTagDetection d : latestDetections) {
                telemetry.addLine(
                        (AprilTagTargeting.isScorable(d, config) ? "[ok] " : "[  ] ")
                                + describe(d)
                );
            }
        } catch (Throwable e) {
            // A telemetry failure should not end the run.
            lastError = describeFailure("telemetry", e);
            telemetry.addLine("telemetry readout failed - " + e);
        }
        if (!lastError.isEmpty()) {
            telemetry.addLine(lastError);
        }
        if (!llSync.isEmpty()) {
            telemetry.addLine("push tag size: " + llSync);
        }
    }

    /** Unplugging a USB webcam throws from here. Note it and keep the dashboard up. */
    private List<AprilTagDetection> fetchDetections() {
        try {
            if (config.isLimelight()) {
                lastLLResult = limelight == null ? null : limelight.getLatestResult();
                return LimelightBridge.toDetections(lastLLResult, config);
            }
            lastLLResult = null;
            if (aprilTag == null) {
                return java.util.Collections.emptyList();
            }
            if (webcam == null) {
                webcam = new TeamWebcam();
            }
            if (webcam.processor() != aprilTag) {
                webcam.bind(aprilTag, telemetry);
            }
            webcam.update();
            return webcam.getDetections();
        } catch (Throwable e) {
            lastError = describeFailure("camera", e);
            return java.util.Collections.emptyList();
        }
    }

    /**
     * This OpMode has no wheel odometry, so the gyro supplies heading and the hive tags supply the
     * rest. In your own OpMode feed the relocalizer your real odometry, see docs/use-in-code.md.
     */
    private void startRelocalizer() {
        imu = null;
        try {
            imu = hardwareMap.tryGet(IMU.class, IMU_NAME);
            if (imu == null) {
                List<IMU> all = hardwareMap.getAll(IMU.class);
                if (all != null && !all.isEmpty()) {
                    imu = all.get(0);
                }
            }
            if (imu != null) {
                // Logo up is what matters. Where the USB port points and where the robot is
                // facing right now do not, the tags sort that out.
                imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            }
        } catch (Throwable e) {
            imu = null;
        }
        if (config.camUpIn == 0) {
            loadMount();
        }
        buildRelocalizer();
    }

    /** Takes the mount of the active camera from its constants, unless nobody filled them in. */
    private void loadMount() {
        if (config.isLimelight()) {
            loadMount(LimelightConstants.X, LimelightConstants.Y, LimelightConstants.Z,
                    LimelightConstants.YAW, LimelightConstants.PITCH);
        } else {
            loadMount(WebcamConstants.X, WebcamConstants.Y, WebcamConstants.Z,
                    WebcamConstants.YAW, WebcamConstants.PITCH);
        }
    }

    private void loadMount(double rightCm, double forwardCm, double upCm, double yaw, double pitch) {
        if (upCm != 0) {
            config.setMount(forwardCm / 2.54, -rightCm / 2.54, upCm / 2.54, yaw, pitch);
        }
    }

    private void buildRelocalizer() {
        relocMount = config.mountKey();
        reloc = new HiveRelocalizer(
                new HiveRelocalizer.Mount(config.camForwardIn, config.camLeftIn, config.camUpIn,
                        config.camYawDeg, config.camPitchDeg),
                imu == null ? HiveRelocalizer.Odometry.NONE
                        : HiveRelocalizer.Odometry.HEADING_ONLY);
    }

    private void updateRelocalizer(List<AprilTagDetection> detections) {
        if (!relocMount.equals(config.mountKey())) {
            buildRelocalizer();
        }
        reloc.odometry(System.nanoTime(), 0, 0, imuYaw());
        if (!config.isLimelight()) {
            reloc.see(HiveSightings.captureNanos(detections), HiveSightings.fromWebcam(detections));
        } else if (lastLLResult != null && lastLLResult.getStaleness() < LIMELIGHT_STALE_MS) {
            reloc.see(HiveSightings.captureNanos(lastLLResult),
                    HiveSightings.fromLimelight(detections));
        }
    }

    private String relocStatus() {
        return config.camUpIn == 0 ? "set the camera mount first (height and pitch), "
                + reloc.status() : reloc.status();
    }

    private double imuYaw() {
        YawPitchRollAngles ypr = imu == null ? null : imu.getRobotYawPitchRollAngles();
        return ypr == null ? 0 : ypr.getYaw(AngleUnit.RADIANS);
    }

    @Override
    public void stop() {
        if (webcam != null) {
            webcam.stop();
            webcam = null;
        }
        reloc = null;
        imu = null;
        if (server != null) {
            server.close();
            server = null;
        }
        if (frameGrabber != null) {
            frameGrabber.setServer(null);
        }
        if (portal != null) {
            portal.close();
            portal = null;
        }
        if (limelight != null) {
            try {
                limelight.stop();
            } catch (Exception ignored) {
            }
            try {
                limelight.close();
            } catch (Exception ignored) {
            }
            limelight = null;
        }
    }

    @Override
    public String snapshotJson() {
        return latestState;
    }

    @Override
    public void applyConfig(String jsonBody) {
        config.applyJson(jsonBody); // applied on the loop thread via consumeDirty()
    }

    /** Tests override this to start on the Limelight. */
    protected AprilTagConfig createConfig() {
        return new AprilTagConfig();
    }

    /** Its own method so tests can swap it out. The real one needs OpenCV from the robot. */
    protected AprilTagProcessor createProcessor() {
        AprilTagProcessor processor = new AprilTagProcessor.Builder().setTagLibrary(perTagLibrary()).setCameraPose(
                TeamWebcam.cameraPosition(), TeamWebcam.cameraAngles()
        ).setDrawAxes(false).setDrawCubeProjection(
                false
        ).setDrawTagOutline(true).setDrawTagID(true).build();
        // Set these now so the very first frame is already at full rate.
        processor.setDecimation(1f);
        processor.setPoseSolver(AprilTagProcessor.PoseSolver.OPENCV_ITERATIVE);
        return processor;
    }

    /**
     * Finds the webcam by its Driver Station name, or takes the first one configured. Null when
     * there is none. It never falls back to a built-in camera, because a Control Hub does not have
     * one.
     */
    static WebcamName resolveWebcam(
            com.qualcomm.robotcore.hardware.HardwareMap hardwareMap, String wanted) {
        if (hardwareMap == null) {
            return null;
        }
        try {
            WebcamName exact = hardwareMap.tryGet(WebcamName.class, wanted);
            if (exact != null) {
                return exact;
            }
        } catch (Throwable ignored) {
            // not under that name, try the others
        }
        try {
            java.util.List<WebcamName> all = hardwareMap.getAll(WebcamName.class);
            if (all != null && !all.isEmpty()) {
                java.util.List<WebcamName> sorted = new java.util.ArrayList<>(all);
                sorted.sort(java.util.Comparator.comparing(
                        w -> w.getDeviceName() == null ? "" : w.getDeviceName()));
                return sorted.get(0);
            }
        } catch (Throwable ignored) {
            // none
        }
        return null;
    }

    /**
     * The Driver Station name a webcam was saved under. {@link WebcamName#getDeviceName()} is the
     * USB product name, which is not the same thing.
     */
    static String configuredName(
            com.qualcomm.robotcore.hardware.HardwareMap hardwareMap,
            WebcamName webcam, String wanted) {
        if (hardwareMap == null || webcam == null) {
            return null;
        }
        try {
            java.util.Set<String> names = hardwareMap.getNamesOf(webcam);
            if (names != null && !names.isEmpty()) {
                if (wanted != null && names.contains(wanted)) {
                    return wanted;
                }
                java.util.List<String> sorted = new java.util.ArrayList<>(names);
                java.util.Collections.sort(sorted);
                return sorted.get(0);
            }
        } catch (Throwable ignored) {
            // keep the name we looked up
        }
        return null;
    }

    /**
     * The SDK tag library with every hive tag registered on its own.
     *
     * <p>SDK 12 merges the four tags of a cell into one {@link AprilTagClusterDetection} with no
     * corners. The relocalizer and the live view both need the single tags. If the clusters cannot
     * be read this is just the stock library.
     */
    public static AprilTagLibrary perTagLibrary() {
        AprilTagLibrary gameLibrary = AprilTagGameDatabase.getCurrentGameTagLibrary();
        AprilTagLibrary.Builder builder = new AprilTagLibrary.Builder().setAllowOverwrite(true);
        builder.addTags(gameLibrary);
        try {
            for (AprilTagClusterMetadata cluster : gameLibrary.getAllClusters()) {
                java.util.List<?> members = clusterMembersOf(cluster);
                int index = 0;
                for (Object member : members) {
                    AprilTagClusterMemberMetadata tag = (AprilTagClusterMemberMetadata) member;
                    index++;
                    // The alliance rule reads the RED or BLUE prefix. Sizes are in the unit of the
                    // cluster.
                    builder.addTag(
                            new AprilTagMetadata(
                                    tag.id, cluster.name + " " + index,
                                    tag.tagsize,
                                    cluster.distanceUnit == null
                                            ? DistanceUnit.INCH : cluster.distanceUnit
                            )
                    );
                }
            }
        } catch (Throwable e) {
            builder = new AprilTagLibrary.Builder();
            builder.addLibrary(gameLibrary);
        }
        return builder.build();
    }

    /**
     * The tags in a cluster. The SDK keeps that list private, so this uses reflection. Empty when
     * it cannot be found.
     */
    static java.util.List<?> clusterMembersOf(AprilTagClusterMetadata cluster) {
        if (cluster == null) {
            return java.util.Collections.emptyList();
        }
        try {
            Field members = AprilTagClusterMetadata.class.getDeclaredField("clusterMembers");
            members.setAccessible(true);
            Object list = members.get(cluster);
            if (list instanceof java.util.List) {
                return (java.util.List<?>) list;
            }
        } catch (Throwable ignored) {
            // renamed in this SDK, look for any list instead
        }
        for (Field f : AprilTagClusterMetadata.class.getDeclaredFields()) {
            if (!java.util.List.class.isAssignableFrom(f.getType())) {
                continue;
            }
            try {
                f.setAccessible(true);
                Object list = f.get(cluster);
                if (list instanceof java.util.List) {
                    return (java.util.List<?>) list;
                }
            } catch (Throwable ignored) {
                // not this one
            }
        }
        return java.util.Collections.emptyList();
    }

    /** The ids of the tags in a cluster, or empty when they cannot be read. */
    static java.util.List<Integer> clusterMemberIds(AprilTagClusterMetadata cluster) {
        java.util.List<Integer> ids = new java.util.ArrayList<>();
        if (cluster == null) {
            return ids;
        }
        try {
            java.lang.reflect.Method m = AprilTagClusterMetadata.class.getDeclaredMethod("getMemberIds");
            m.setAccessible(true);
            Object result = m.invoke(cluster);
            if (result instanceof java.util.List) {
                for (Object o : (java.util.List<?>) result) {
                    if (o instanceof Integer) {
                        ids.add((Integer) o);
                    }
                }
                return ids;
            }
        } catch (Throwable ignored) {
            // try the member list
        }
        for (Object member : clusterMembersOf(cluster)) {
            if (member instanceof AprilTagClusterMemberMetadata) {
                ids.add(((AprilTagClusterMemberMetadata) member).id);
            }
        }
        return ids;
    }

    protected void rebuildPortal() {
        if (flipProcessor == null) {
            flipProcessor = new UpsideDownFlipProcessor(config);
        }
        if (frameGrabber == null) {
            frameGrabber = new MjpegFrameGrabber();
        }
        frameGrabber.setServer(server);
        if (portal != null) {
            try {
                portal.close();
            } catch (Exception ignored) {
            }
        }
        VisionPortal.Builder builder = new VisionPortal.Builder();
        if ("BACK".equalsIgnoreCase(config.cameraName) || "FRONT".equalsIgnoreCase(config.cameraName)) {
            // An RC phone using its own camera.
            cameraUsedName = config.cameraName.toUpperCase(Locale.US);
            builder.setCamera(BuiltinCameraDirection.valueOf(cameraUsedName));
        } else {
            WebcamName webcam = resolveWebcam(hardwareMap, config.cameraName);
            if (webcam != null) {
                String used = configuredName(hardwareMap, webcam, config.cameraName);
                cameraUsedName = used == null || used.isEmpty() ? config.cameraName : used;
                if (!cameraUsedName.equals(config.cameraName)) {
                    // Not the camera that was asked for, so say so and use its real name from now
                    // on.
                    lastError = "webcam '" + config.cameraName + "' is not in the Driver Station"
                            + " config; using '" + cameraUsedName + "' instead. Rename it in the"
                            + " RC config or fix the camera name box.";
                    telemetry.addLine(lastError);
                    config.cameraName = cameraUsedName;
                }
                builder.setCamera(webcam);
            } else {
                cameraUsedName = "BACK (no webcam found)";
                lastError = "no USB webcam in the Driver Station config (looked for '"
                        + config.cameraName + "'); using the BACK camera, which most Control Hubs"
                        + " do not have - this will detect nothing. Add the webcam in the RC"
                        + " config, or type its exact name in the camera name box.";
                telemetry.addLine(lastError);
                builder.setCamera(BuiltinCameraDirection.BACK);
            }
        }
        java.util.List<int[]> ladder = AprilTagConfig.streamLadder(
                config.resolution, config.streamFormat);
        if (ladderIndex < 0 || ladderIndex >= ladder.size()) {
            ladderIndex = 0;
        }
        int[] combo = ladder.get(ladderIndex);
        activeResolution = combo[0];
        activeStreamFormat = combo[1];
        resUsed = AprilTagConfig.RES_NAMES[activeResolution];
        fmtUsed = activeStreamFormat == AprilTagConfig.STREAM_MJPEG ? "MJPEG" : "YUY2";
        portalBuiltNanos = System.nanoTime();
        streamingOk = false;
        builder.setCameraResolution(new Size(
                AprilTagConfig.RES_W[activeResolution],
                AprilTagConfig.RES_H[activeResolution]));
        boolean builtinCamera = "BACK".equalsIgnoreCase(config.cameraName)
                || "FRONT".equalsIgnoreCase(config.cameraName)
                || cameraUsedName.startsWith("BACK") || cameraUsedName.startsWith("FRONT");
        if (!builtinCamera) {
            // Some cameras only stream certain formats. If this one does not start,
            // checkStreamLadder() tries the next.
            builder.setStreamFormat(activeStreamFormat == AprilTagConfig.STREAM_MJPEG
                    ? VisionPortal.StreamFormat.MJPEG : VisionPortal.StreamFormat.YUY2);
        }
        portal = builder.enableLiveView(config.liveView)
                // Order matters: flip first so everything after it sees an upright image, then
                // grab the frame before the AprilTag processor changes it.
                .addProcessor(flipProcessor).addProcessor(frameGrabber).addProcessor(aprilTag).build();

        lastResolution = config.resolution;
        lastStreamFormat = config.streamFormat;
        lastCameraName = config.cameraName;
        lastFocusApplied = "";
        lastFocusLengthApplied = Double.NaN;
        lastLiveView = config.liveView;
        pendingCameraApply = true;
        lastExposureApplied = Long.MIN_VALUE;
        lastGainApplied = Integer.MIN_VALUE;
        cameraControlsProbed = false;
    }

    private void startLimelight() {
        try {
            limelight = hardwareMap.get(Limelight3A.class, config.limelightName);
            lastPollHzApplied = config.limelightPollHz;
            limelight.setPollRateHz(lastPollHzApplied);
            limelight.start();
            lastPipelineApplied = Integer.MIN_VALUE;
            String where = limelight.getConnectionInfo();
            telemetry.addLine(
                    "Limelight: " + config.limelightName
                            + (where == null || where.isEmpty() ? "" : " @ " + where)
            );
        } catch (Exception e) {
            limelight = null;
            lastError = "limelight '" + config.limelightName + "' not found (" + e + ")";
            telemetry.addLine(lastError);
        }
    }

    private void applyLimelightSettings() {
        if (limelight == null) {
            return;
        }
        if (config.limelightPollHz != lastPollHzApplied) {
            lastPollHzApplied = config.limelightPollHz;
            limelight.setPollRateHz(lastPollHzApplied);
        }
    }

    /**
     * Sends the chosen pipeline again if the camera is on another one, which happens when it
     * restarts. -1 leaves it alone.
     */
    private void keepLimelightPipeline() {
        int want = config.limelightPipeline;
        if (limelight == null || !config.isLimelight() || want < 0) {
            return;
        }
        long now = System.nanoTime();
        boolean changed = want != lastPipelineApplied;
        LLResult r = lastLLResult;
        boolean drifted = r != null && r.isValid() && r.getPipelineIndex() != want
                && now - lastPipelineSwitchNanos >= PIPELINE_RETRY_NANOS;
        if (!changed && !drifted) {
            return;
        }
        lastPipelineApplied = want;
        lastPipelineSwitchNanos = now;
        try {
            if (!limelight.pipelineSwitch(want)) {
                lastError = "Limelight refused pipeline " + want;
            }
        } catch (Exception e) {
            lastError = describeFailure("pipeline", e);
        }
    }

    /**
     * Handles "push tag size": reads the pipeline from the Limelight, changes only the tag size
     * and uploads it. Writes nothing if it is not sure which number is the size.
     */
    protected void syncTagSizeToLimelight() {
        try {
            if (limelight == null || !config.isLimelight()) {
                llSync = "not in Limelight mode";
                return;
            }
            if (!limelight.isConnected()) {
                llSync = "the Limelight is not responding";
                return;
            }
            LLStatus status = limelight.getStatus();
            int slot = status == null ? -1 : status.getPipelineIndex();
            String type = status == null ? null : status.getPipelineType();
            if (slot < 0) {
                llSync = "no pipeline status from the Limelight";
                return;
            }
            if (type != null && !type.isEmpty() && !"pipe_fiducial".equals(type)) {
                llSync = "pipeline " + slot + " is " + type + ", not AprilTag - select an "
                        + "AprilTag pipeline in the Limelight UI first";
                return;
            }
            String base = llRestBase();
            if (base == null) {
                llSync = "no address for the Limelight's REST API";
                return;
            }
            String url = base + "/pipeline-atindex?index=" + slot;
            String json = httpGetJson(url);
            if (json == null) {
                llSync = "no response from " + url;
                return;
            }
            LimelightBridge.PipelinePatch patch = LimelightBridge.patchTagSize(json, config.tagSizeIn);
            if (patch.json == null) {
                llSync = "pipeline " + slot + ": " + patch.message;
                return;
            }
            if (!uploadPipelineJson(patch.json, slot)) {
                llSync = "pipeline " + slot + ": the Limelight rejected the upload";
                return;
            }
            try {
                limelight.reloadPipeline();
            } catch (Exception ignored) {
                // It is saved either way and used the next time the pipeline loads.
            }
            llSync = "pipeline " + slot + ": " + patch.message + " - uploaded";
        } catch (Exception e) {
            llSync = "sync failed: " + e;
        }
    }

    /**
     * Where to reach the Limelight: the host typed on the dashboard, else the address the SDK
     * uses.
     */
    protected String llRestBase() {
        String host = config == null ? null : config.limelightHost;
        if (host != null && !host.isEmpty()) {
            return "http://" + host + ":5807";
        }
        if (limelight == null) {
            return null;
        }
        try {
            Field f = Limelight3A.class.getDeclaredField("baseUrl");
            f.setAccessible(true);
            Object v = f.get(limelight);
            if (v instanceof String && !((String) v).isEmpty()) {
                return (String) v;
            }
        } catch (Throwable ignored) {
            // use the connection info
        }
        String info = limelightIp();
        if (info == null || info.isEmpty()) {
            return null;
        }
        Matcher ip = Pattern.compile("\\d{1,3}(\\.\\d{1,3}){3}").matcher(info);
        if (ip.find()) {
            return "http://" + ip.group() + ":5807";
        }
        if (info.indexOf(':') < 0 && info.indexOf('/') < 0) {
            return "http://" + info + ":5807"; // a bare hostname, e.g. limelight.local
        }
        return null;
    }

    /** Its own method so tests can fake the network. */
    protected String httpGetJson(String url) throws IOException {
        HttpURLConnection conn = AprilTagDashboardServer.open(url);
        try {
            conn.setRequestMethod("GET");
            conn.setConnectTimeout(1000);
            conn.setReadTimeout(1500);
            if (conn.getResponseCode() != 200) {
                return null;
            }
            try (InputStream in = conn.getInputStream()) {
                ByteArrayOutputStream buf = new ByteArrayOutputStream(16 * 1024);
                byte[] chunk = new byte[8192];
                int n;
                while ((n = in.read(chunk)) != -1 && buf.size() < 256 * 1024) {
                    buf.write(chunk, 0, n);
                }
                return new String(buf.toByteArray(), java.nio.charset.StandardCharsets.UTF_8);
            }
        } finally {
            conn.disconnect();
        }
    }

    /** Its own method so tests can fake the network. */
    protected boolean uploadPipelineJson(String json, int slot) {
        return limelight != null && limelight.uploadPipeline(json, slot);
    }

    /** Runs on the loop thread, so the two cameras are never on at once. */
    private void switchSource() {
        String from = lastCameraMode;
        String to = AprilTagConfig.normalizeMode(config.cameraMode);
        config.cameraMode = to;
        lastCameraMode = to;

        if (AprilTagConfig.MODE_LIMELIGHT.equals(to)) {
            if (portal != null) {
                try {
                    portal.close();
                } catch (Exception ignored) {
                }
                portal = null;
            }
            startLimelight();
        } else {
            if (limelight != null) {
                try {
                    limelight.stop();
                } catch (Exception ignored) {
                }
                try {
                    limelight.close();
                } catch (Exception ignored) {
                }
                limelight = null;
            }
            if (aprilTag == null) {
                aprilTag = createProcessor();
            }
            ladderIndex = 0;
            ladderExhausted = false;
            rebuildPortal();
        }
        lastError = "";
        telemetry.addLine("source " + from + " -> " + to);
        loadMount();
        buildRelocalizer();
    }

    private String camStateText() {
        if (config != null && config.isLimelight()) {
            if (limelight == null) {
                return "LIMELIGHT:MISSING";
            }
            if (!limelight.isConnected()) {
                return "LIMELIGHT:OFFLINE";
            }
            long staleMs = limelight.getTimeSinceLastUpdate();
            return staleMs > 2000 ? "LIMELIGHT:STALE" : "LIMELIGHT:OK";
        }
        return portal == null ? "CLOSED" : portal.getCameraState().name();
    }

    private double currentFps() {
        if (config != null && config.isLimelight()) {
            if (limelight == null || !limelight.isConnected()) {
                return 0;
            }
            LLStatus status = limelight.getStatus();
            return status == null ? 0 : status.getFps();
        }
        return portal == null ? 0 : portal.getFps();
    }

    private void applyToVision() {
        if (aprilTag != null) {
            aprilTag.setDecimation(
                    Math.max(
                            AprilTagConfig.DECIMATION_MIN,
                            Math.min(AprilTagConfig.DECIMATION_MAX, config.decimation)
                    )
            );
            try {
                AprilTagProcessor.PoseSolver solver = AprilTagProcessor.PoseSolver.valueOf(config.poseSolver);
                if (solver == AprilTagProcessor.PoseSolver.APRILTAG_BUILTIN) {
                    solver = AprilTagProcessor.PoseSolver.OPENCV_ITERATIVE;
                }
                aprilTag.setPoseSolver(solver);
            } catch (Exception e) {
                lastError = "unknown pose solver: " + config.poseSolver;
                aprilTag.setPoseSolver(AprilTagProcessor.PoseSolver.OPENCV_ITERATIVE);
            }
        }

        if (portal != null
                && (config.resolution != lastResolution || config.streamFormat != lastStreamFormat
                || !config.cameraName.equals(lastCameraName))) {
            // New camera settings, so start again from what was asked for.
            ladderIndex = 0;
            ladderExhausted = false;
            rebuildPortal(); // resolution / format / camera changes need a new portal
        }

        if (portal != null && config.liveView != lastLiveView) {
            if (config.liveView) {
                portal.resumeLiveView();
            } else {
                portal.stopLiveView();
            }
            lastLiveView = config.liveView;
        }

        pendingCameraApply = true;
    }

    private void applyCameraControls() {
        if (portal == null) {
            return;
        }
        try {
            applyExposure();
        } catch (Throwable e) {
            // Not marked as applied, so the next change tries again.
            lastError = "exposure: " + describeFailure("exposure", e);
        }
        try {
            applyGain();
        } catch (Throwable e) {
            lastError = "gain: " + describeFailure("gain", e);
        }
        try {
            applyFocus();
        } catch (Throwable e) {
            lastError = "focus: " + describeFailure("focus", e);
        }
        updateCameraControlStatus();
    }

    /**
     * Sets the exposure and checks what the camera did with it. Webcams disagree on which auto
     * mode they have, so try each one.
     */
    private void applyExposure() {
        if (config.exposureUs == lastExposureApplied) {
            return;
        }
        ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
        if (exposure == null || !safeExposureSupported(exposure)) {
            expSupported = false;
            expModesSupported = "";
            expModeActual = "";
            lastError = "exposure: this camera reports no exposure control, so the exposure"
                    + " sliders cannot change the image (fixed firmware exposure).";
            lastExposureApplied = config.exposureUs;
            return;
        }
        expSupported = true;
        expModesSupported = exposureModesSupported(exposure);
        if (config.exposureUs <= 0) {
            boolean ok = false;
            ExposureControl.Mode used = null;
            for (ExposureControl.Mode mode : AUTO_EXPOSURE_MODES) {
                if (safeExposureModeSupported(exposure, mode)
                        && safeSetExposureMode(exposure, mode)) {
                    ok = true;
                    used = mode;
                    break;
                }
            }
            expModeActual = used != null ? used.name()
                    : safeName(safeGetExposureMode(exposure));
            if (!ok) {
                lastError = "auto exposure refused: camera accepts none of Auto /"
                        + " ContinuousAuto / AperturePriority / ShutterPriority (supported:"
                        + (expModesSupported.isEmpty() ? " none reported" : " " + expModesSupported)
                        + "). Manual exposure may still work.";
            }
        } else {
            long want = config.exposureUs;
            long minUs = safeMinExposure(exposure);
            long maxUs = safeMaxExposure(exposure);
            if (minUs != ExposureControl.unknownExposure
                    && maxUs != ExposureControl.unknownExposure && minUs >= 0 && maxUs > minUs) {
                want = Math.max(minUs, Math.min(maxUs, want));
            }
            boolean modeOk = safeExposureModeSupported(exposure, ExposureControl.Mode.Manual)
                    && safeSetExposureMode(exposure, ExposureControl.Mode.Manual);
            boolean setOk = modeOk && safeSetExposure(exposure, want);
            expModeActual = safeName(safeGetExposureMode(exposure));
            if (!setOk) {
                lastError = "manual exposure refused at " + want + " us (mode set ok=" + modeOk
                        + ", supported:" + (expModesSupported.isEmpty() ? " none" : " " + expModesSupported)
                        + ").";
            }
        }
        lastExposureApplied = config.exposureUs;
    }

    private void applyGain() {
        if (config.gain == lastGainApplied) {
            return;
        }
        if (config.gain < 0) {
            lastGainApplied = config.gain; // -1 means leave it alone; nothing to push
            return;
        }
        GainControl gain = portal.getCameraControl(GainControl.class);
        if (gain == null) {
            gainSupported = false;
            lastError = "gain: this camera reports no gain control.";
            lastGainApplied = config.gain;
            return;
        }
        gainSupported = true;
        int want = config.gain;
        try {
            int lo = gain.getMinGain();
            int hi = gain.getMaxGain();
            if (hi > lo) {
                want = Math.max(lo, Math.min(hi, want));
            }
        } catch (Throwable ignored) {
            // The camera has the last word on the range.
        }
        boolean ok = false;
        try {
            ok = gain.setGain(want);
        } catch (Throwable e) {
            lastError = "gain: " + e;
        }
        if (!ok) {
            // Gain only takes effect with Manual exposure on UVC cameras.
            lastError = "gain refused at " + want + " - gain applies in Manual exposure mode"
                    + " only; untick auto exposure first, then set gain.";
        }
        lastGainApplied = config.gain;
    }

    /**
     * Sets autofocus. A fixed lens has no focus modes, so tell the driver to turn the lens ring.
     */
    private void applyFocus() {
        String wantMode = AprilTagConfig.normalizeFocusMode(config.focusMode);
        boolean lengthWanted = AprilTagConfig.FOCUS_FIXED.equals(wantMode)
                && config.focusLength >= 0;
        if (wantMode.equals(lastFocusApplied)
                && (!lengthWanted || config.focusLength == lastFocusLengthApplied)) {
            return;
        }
        FocusControl focus = portal.getCameraControl(FocusControl.class);
        if (focus == null) {
            focusSupported = false;
            focusModesSupported = "";
            focusModeActual = "";
            lastError = "focus: this camera reports no focus control (fixed-focus lens).";
            lastFocusApplied = wantMode;
            lastFocusLengthApplied = config.focusLength;
            return;
        }
        focusModesSupported = focusModesSupported(focus);
        focusSupported = !focusModesSupported.isEmpty() || safeFocusLengthSupported(focus);
        if (AprilTagConfig.FOCUS_UNCHANGED.equals(wantMode)) {
            focusModeActual = safeName(safeGetFocusMode(focus));
            lastFocusApplied = wantMode;
            lastFocusLengthApplied = config.focusLength;
            return;
        }
        FocusControl.Mode[] candidates;
        switch (wantMode) {
            case AprilTagConfig.FOCUS_AUTO:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.Auto,
                        FocusControl.Mode.ContinuousAuto};
                break;
            case AprilTagConfig.FOCUS_CONTINUOUS:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.ContinuousAuto,
                        FocusControl.Mode.Auto};
                break;
            case AprilTagConfig.FOCUS_FIXED:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.Fixed};
                break;
            case AprilTagConfig.FOCUS_INFINITY:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.Infinity};
                break;
            case AprilTagConfig.FOCUS_MACRO:
                candidates = new FocusControl.Mode[]{FocusControl.Mode.Macro};
                break;
            default:
                candidates = new FocusControl.Mode[0];
                break;
        }
        boolean ok = false;
        FocusControl.Mode used = null;
        for (FocusControl.Mode mode : candidates) {
            if (safeFocusModeSupported(focus, mode) && safeSetFocusMode(focus, mode)) {
                ok = true;
                used = mode;
                break;
            }
        }
        boolean lengthOk = true;
        if (ok && lengthWanted && safeFocusLengthSupported(focus)) {
            double want = config.focusLength;
            double lo = safeMinFocus(focus);
            double hi = safeMaxFocus(focus);
            if (!Double.isNaN(lo) && !Double.isNaN(hi) && hi > lo) {
                want = Math.max(lo, Math.min(hi, want));
            }
            lengthOk = safeSetFocusLength(focus, want);
        }
        focusModeActual = used != null ? used.name() : safeName(safeGetFocusMode(focus));
        if (!ok) {
            lastError = "autofocus refused for " + wantMode + ": camera accepts no matching"
                    + " focus mode (supported:"
                    + (focusModesSupported.isEmpty() ? " none - fixed-focus lens?"
                    : " " + focusModesSupported)
                    + "). Arducam OV9281 lenses are manual-focus only; turn the lens ring.";
        } else if (!lengthOk) {
            lastError = "manual focus length refused at " + config.focusLength + ".";
        }
        lastFocusApplied = wantMode;
        lastFocusLengthApplied = config.focusLength;
    }

    /** Reads what the camera supports, once. */
    private void probeCameraControls() {
        try {
            ExposureControl exposure = portal.getCameraControl(ExposureControl.class);
            if (exposure != null) {
                expSupported = safeExposureSupported(exposure);
                if (expSupported) {
                    cachedExpMin = safeMinExposure(exposure);
                    cachedExpMax = safeMaxExposure(exposure);
                    expModesSupported = exposureModesSupported(exposure);
                    expModeActual = safeName(safeGetExposureMode(exposure));
                    long cur = safeGetExposure(exposure);
                    expActualUs = cur == ExposureControl.unknownExposure ? -1 : cur;
                }
            }
        } catch (Throwable ignored) {
            // keep the default range
        }
        try {
            GainControl gain = portal.getCameraControl(GainControl.class);
            if (gain != null) {
                gainSupported = true;
                cachedGainMin = gain.getMinGain();
                cachedGainMax = gain.getMaxGain();
            }
        } catch (Throwable ignored) {
            // keep the default range
        }
        try {
            FocusControl focus = portal.getCameraControl(FocusControl.class);
            if (focus != null) {
                focusModesSupported = focusModesSupported(focus);
                focusSupported = !focusModesSupported.isEmpty()
                        || safeFocusLengthSupported(focus);
                if (focusSupported) {
                    cachedFocusMin = safeMinFocus(focus);
                    cachedFocusMax = safeMaxFocus(focus);
                    focusModeActual = safeName(safeGetFocusMode(focus));
                }
            }
        } catch (Throwable ignored) {
            // keep the default range
        }
        updateCameraControlStatus();
    }

    private void updateCameraControlStatus() {
        if (portal == null || config.isLimelight()) {
            cameraControlStatus = "";
            return;
        }
        StringBuilder sb = new StringBuilder("camera controls: exposure ");
        if (expSupported) {
            sb.append(expModesSupported.isEmpty() ? "supported" : "[" + expModesSupported + "]");
            sb.append(" now ").append(expModeActual.isEmpty() ? "?" : expModeActual);
        } else {
            sb.append("NOT supported by this camera");
        }
        sb.append(" / focus ");
        if (focusSupported) {
            sb.append(focusModesSupported.isEmpty() ? "length only" : "[" + focusModesSupported + "]");
            sb.append(" now ").append(focusModeActual.isEmpty() ? "?" : focusModeActual);
        } else {
            sb.append("NOT supported (fixed-focus lens?)");
        }
        sb.append(" / gain ").append(gainSupported ? "supported" : "NOT supported");
        cameraControlStatus = sb.toString();
    }

    private static String safeName(Enum<?> mode) {
        return mode == null ? "" : mode.name();
    }

    private static String exposureModesSupported(ExposureControl e) {
        StringBuilder sb = new StringBuilder();
        for (ExposureControl.Mode m : ExposureControl.Mode.values()) {
            if (m != ExposureControl.Mode.Unknown && safeExposureModeSupported(e, m)) {
                if (sb.length() > 0) sb.append(',');
                sb.append(m.name());
            }
        }
        return sb.toString();
    }

    private static String focusModesSupported(FocusControl f) {
        StringBuilder sb = new StringBuilder();
        for (FocusControl.Mode m : FocusControl.Mode.values()) {
            if (m != FocusControl.Mode.Unknown && safeFocusModeSupported(f, m)) {
                if (sb.length() > 0) sb.append(',');
                sb.append(m.name());
            }
        }
        return sb.toString();
    }

    private static boolean safeExposureSupported(ExposureControl e) {
        try { return e.isExposureSupported(); } catch (Throwable t) { return false; }
    }

    private static boolean safeExposureModeSupported(ExposureControl e, ExposureControl.Mode m) {
        try { return e.isModeSupported(m); } catch (Throwable t) { return false; }
    }

    private static boolean safeSetExposureMode(ExposureControl e, ExposureControl.Mode m) {
        try { return e.setMode(m); } catch (Throwable t) { return false; }
    }

    private static ExposureControl.Mode safeGetExposureMode(ExposureControl e) {
        try { return e.getMode(); } catch (Throwable t) { return null; }
    }

    private static long safeMinExposure(ExposureControl e) {
        try { return e.getMinExposure(TimeUnit.MICROSECONDS); }
        catch (Throwable t) { return ExposureControl.unknownExposure; }
    }

    private static long safeMaxExposure(ExposureControl e) {
        try { return e.getMaxExposure(TimeUnit.MICROSECONDS); }
        catch (Throwable t) { return ExposureControl.unknownExposure; }
    }

    private static long safeGetExposure(ExposureControl e) {
        try { return e.getExposure(TimeUnit.MICROSECONDS); }
        catch (Throwable t) { return ExposureControl.unknownExposure; }
    }

    private static boolean safeSetExposure(ExposureControl e, long us) {
        try { return e.setExposure(us, TimeUnit.MICROSECONDS); } catch (Throwable t) { return false; }
    }

    private static boolean safeFocusModeSupported(FocusControl f, FocusControl.Mode m) {
        try { return f.isModeSupported(m); } catch (Throwable t) { return false; }
    }

    private static boolean safeSetFocusMode(FocusControl f, FocusControl.Mode m) {
        try { return f.setMode(m); } catch (Throwable t) { return false; }
    }

    private static FocusControl.Mode safeGetFocusMode(FocusControl f) {
        try { return f.getMode(); } catch (Throwable t) { return null; }
    }

    private static boolean safeFocusLengthSupported(FocusControl f) {
        try { return f.isFocusLengthSupported(); } catch (Throwable t) { return false; }
    }

    private static double safeMinFocus(FocusControl f) {
        try { return f.getMinFocusLength(); } catch (Throwable t) { return Double.NaN; }
    }

    private static double safeMaxFocus(FocusControl f) {
        try { return f.getMaxFocusLength(); } catch (Throwable t) { return Double.NaN; }
    }

    private static boolean safeSetFocusLength(FocusControl f, double len) {
        try { return f.setFocusLength(len); } catch (Throwable t) { return false; }
    }

    /**
     * Rebuilds the portal with the next format when no frames arrive. Some Arducams give a black
     * picture in YUY2, for example. Leaves a portal that has streamed alone.
     */
    private void checkStreamLadder() {
        if (portal == null || config.isLimelight() || ladderExhausted) {
            return;
        }
        long now = System.nanoTime();
        if (portalBuiltNanos != 0 && now - portalBuiltNanos < STREAM_RETRY_NANOS) {
            return; // still opening / starting the stream
        }
        boolean streaming = false;
        double fps = 0;
        try {
            streaming = portal.getCameraState() == VisionPortal.CameraState.STREAMING;
            fps = portal.getFps();
        } catch (Throwable e) {
            lastError = describeFailure("stream check", e);
            return;
        }
        if (streaming && fps > 0.5) {
            streamingOk = true;
            return;
        }
        if (streamingOk) {
            return; // was streaming; a hiccup is not a reason to rebuild
        }
        java.util.List<int[]> ladder = AprilTagConfig.streamLadder(
                config.resolution, config.streamFormat);
        if (ladderIndex + 1 < ladder.size()) {
            int triedRes = activeResolution;
            int triedFmt = activeStreamFormat;
            ladderIndex++;
            int[] next = ladder.get(ladderIndex);
            lastError = "camera did not stream at " + resName(triedRes) + " " + fmtName(triedFmt)
                    + " (cam=" + camStateText() + ") - retrying " + resName(next[0]) + " "
                    + fmtName(next[1]) + ". Some cameras (Arducam global shutter) only"
                    + " stream certain resolutions in MJPEG, not YUY2.";
            telemetry.addLine(lastError);
            rebuildPortal();
        } else {
            ladderExhausted = true;
            lastError = "camera never streamed at any tried resolution/format: "
                    + ladderDescription(ladder) + " (cam=" + camStateText() + "). Check the"
                    + " device chip / RC camera name, the USB cable or port (Arducam may"
                    + " need a powered hub), and that the lens cap is off.";
            telemetry.addLine(lastError);
        }
    }

    private static String resName(int resIndex) {
        return resIndex >= 0 && resIndex < AprilTagConfig.RES_NAMES.length
                ? AprilTagConfig.RES_NAMES[resIndex] : "?";
    }

    private static String fmtName(int fmt) {
        return fmt == AprilTagConfig.STREAM_MJPEG ? "MJPEG" : "YUY2";
    }

    private static String ladderDescription(java.util.List<int[]> ladder) {
        StringBuilder sb = new StringBuilder();
        for (int[] c : ladder) {
            if (sb.length() > 0) sb.append(", ");
            sb.append(resName(c[0])).append(' ').append(fmtName(c[1]));
        }
        return sb.toString();
    }

    private String limelightIp() {
        if (limelight == null) {
            return null;
        }
        try {
            return limelight.getConnectionInfo();
        } catch (Exception e) {
            return null;
        }
    }

    /** Uses the result we already have, getStatus() would be another HTTP call. */
    private String llPipeText() {
        LLResult r = lastLLResult;
        if (r == null || !r.isValid()) {
            return "";
        }
        String type = r.getPipelineType();
        return r.getPipelineIndex() + "/" + (type == null || type.isEmpty() ? "?" : type);
    }

    private String streamUrl() {
        return "/stream.mjpg";
    }

    /** The Limelight's plain video feed on port 5802, or empty when there is none. */
    protected String llStreamUrl() {
        String rest = llRestBase(); // http://<host>:5807
        if (rest == null) {
            return "";
        }
        int scheme = rest.indexOf("//");
        int port = rest.lastIndexOf(':');
        if (port <= scheme) {
            return "";
        }
        return rest.substring(0, port) + ":5802/";
    }

    /** The server relays the Limelight feed, and only while someone is watching. */
    private void updateStreamRelay() {
        if (server == null) {
            return;
        }
        server.setRelayUrl(config != null && config.isLimelight() ? llStreamUrl() : "");
    }

    /** The relocalizer's answer, in the shape the field map on the dashboard reads. */
    private void appendReloc(StringBuilder sb) {
        double[] p = reloc.pose();
        double[] seen = reloc.lastVision();
        sb.append("\"reloc\":{");
        AprilTagConfig.field(sb, "located", p != null).append(',');
        AprilTagConfig.field(sb, "x", p == null ? 0 : p[0], 2).append(',');
        AprilTagConfig.field(sb, "y", p == null ? 0 : p[1], 2).append(',');
        AprilTagConfig.field(sb, "heading", p == null ? 0 : Math.toDegrees(p[2]), 1).append(',');
        AprilTagConfig.field(sb, "fixes", (double) reloc.corrections()).append(',');
        AprilTagConfig.field(sb, "lastErr", reloc.lastCorrection(), 2).append(',');
        AprilTagConfig.field(sb, "msg", relocStatus()).append(',');
        sb.append("\"origin\":{\"x\":0,\"y\":0},");
        sb.append("\"vision\":{");
        AprilTagConfig.field(sb, "has", seen != null).append(',');
        AprilTagConfig.field(sb, "x", seen == null ? 0 : seen[0], 2).append(',');
        AprilTagConfig.field(sb, "y", seen == null ? 0 : seen[1], 2).append("},");
        sb.append("\"tags\":[");
        boolean first = true;
        for (double[] t : reloc.tagsInUse()) {
            if (!first) {
                sb.append(',');
            }
            first = false;
            sb.append('{');
            AprilTagConfig.field(sb, "id", t[0]).append(',');
            AprilTagConfig.field(sb, "x", t[1], 2).append(',');
            AprilTagConfig.field(sb, "y", t[2], 2).append(',');
            AprilTagConfig.field(sb, "z", t[3], 2).append('}');
        }
        sb.append("]}");
    }

    private String buildStateJson() {
        StringBuilder sb = new StringBuilder(4096);
        sb.append('{');
        AprilTagConfig.field(sb, "camState", camStateText()).append(',');
        AprilTagConfig.field(sb, "cameraUsed", cameraUsedName).append(',');
        AprilTagConfig.field(sb, "fps", currentFps(), 1).append(',');
        AprilTagConfig.field(sb, "loopMs", (double) loopMs).append(',');
        AprilTagConfig.field(sb, "ip", AprilTagDashboardServer.firstLanIp()).append(',');
        AprilTagConfig.field(sb, "llIp", limelightIp()).append(',');
        AprilTagConfig.field(sb, "llSync", llSync).append(',');
        AprilTagConfig.field(sb, "llPipe", llPipeText()).append(',');
        AprilTagConfig.field(sb, "error", lastError).append(',');
        // A relative URL works over wifi and over adb reverse.
        AprilTagConfig.field(sb, "streamUrl", streamUrl()).append(',');

        // The slider ranges this camera allows, read once when it started.
        if (!cameraControlsProbed && portal != null
                && portal.getCameraState() == VisionPortal.CameraState.STREAMING) {
            probeCameraControls();
            cameraControlsProbed = true;
        }
        AprilTagConfig.field(sb, "expMinUs", (double) cachedExpMin).append(',');
        AprilTagConfig.field(sb, "expMaxUs", (double) cachedExpMax).append(',');
        AprilTagConfig.field(sb, "gainMin", (double) cachedGainMin).append(',');
        AprilTagConfig.field(sb, "gainMax", (double) cachedGainMax).append(',');
        AprilTagConfig.field(sb, "expSupported", expSupported).append(',');
        AprilTagConfig.field(sb, "expModes", expModesSupported).append(',');
        AprilTagConfig.field(sb, "expModeActual", expModeActual).append(',');
        AprilTagConfig.field(sb, "expActualUs", (double) expActualUs).append(',');
        AprilTagConfig.field(sb, "focusSupported", focusSupported).append(',');
        AprilTagConfig.field(sb, "focusModes", focusModesSupported).append(',');
        AprilTagConfig.field(sb, "focusModeActual", focusModeActual).append(',');
        AprilTagConfig.field(sb, "focusMin", cachedFocusMin, 3).append(',');
        AprilTagConfig.field(sb, "focusMax", cachedFocusMax, 3).append(',');
        AprilTagConfig.field(sb, "resUsed", resUsed).append(',');
        AprilTagConfig.field(sb, "fmtUsed", fmtUsed).append(',');
        AprilTagConfig.field(sb, "camCtlStatus", cameraControlStatus).append(',');
        if (reloc != null) {
            appendReloc(sb);
            sb.append(',');
        }

        sb.append("\"config\":").append(config.toJson()).append(',');

        AprilTagDetection target = null;
        String targetWhy = "";
        try {
            target = AprilTagTargeting.bestTarget(latestDetections, config);
            if (target == null) {
                targetWhy = AprilTagTargeting.noTargetReason(latestDetections, config);
            }
        } catch (Throwable e) {
            // Keep serving the page if this SDK is missing those classes.
            lastError = describeFailure("targeting", e);
            target = null;
            targetWhy = "targeting failed - " + e;
        }
        if (target == null) {
            sb.append("\"target\":null,");
        } else {
            sb.append("\"target\":");
            appendDetection(sb, target);
            sb.append(',');
        }
        AprilTagConfig.field(sb, "targetWhy", targetWhy).append(',');

        // Check the nearest cell even if it is not scorable, since a tipped one never is.
        AprilTagDetection nearest = null;
        for (AprilTagDetection d : latestDetections) {
            if (d.ftcPose != null
                    && (nearest == null || d.ftcPose.range < nearest.ftcPose.range)) {
                nearest = d;
            }
        }
        double hivePitch = nearest == null ? Double.NaN : nearest.ftcPose.pitch;
        boolean isTipped = AprilTagConfig.isTipped(
                hivePitch, config.hiveBaselinePitchDeg,
                config.hiveTippedThresholdDeg
        );
        sb.append("\"hive\":{");
        AprilTagConfig.field(sb, "isTipped", isTipped).append(',');
        AprilTagConfig.field(sb, "pitch", hivePitch, 1).append(',');
        AprilTagConfig.field(sb, "baselinePitchDeg", config.hiveBaselinePitchDeg, 1).append(',');
        AprilTagConfig.field(sb, "thresholdDeg", config.hiveTippedThresholdDeg, 1).append(',');
        AprilTagConfig.field(sb, "visible", nearest != null);
        sb.append("},");

        // List every tag. The scorable flag marks the ones that pass.
        sb.append("\"detections\":[");
        boolean first = true;
        for (AprilTagDetection d : latestDetections) {
            if (!first) {
                sb.append(',');
            }
            first = false;
            appendDetection(sb, d);
        }
        sb.append("]}");
        return sb.toString();
    }

    /** One bad tag still gets a valid row, or the whole page would stop updating. */
    private void appendDetection(StringBuilder sb, AprilTagDetection d) {
        StringBuilder one = new StringBuilder(256);
        try {
            appendDetectionFields(one, d);
            sb.append(one);
        } catch (Throwable e) {
            lastError = describeFailure("detection", e);
            sb.append("{\"kind\":\"single\",\"name\":null,\"id\":-1,\"ids\":[],\"meta\":false,").append(
                    "\"scorable\":false,\"percent\":0,\"margin\":0,\"hamming\":0,"
            ).append("\"hasPose\":false,\"range\":null,\"bearing\":null,\"elevation\":null,").append(
                    "\"x\":null,\"y\":null,\"z\":null,\"pitch\":null,\"roll\":null,"
            ).append("\"yaw\":null}");
        }
    }

    private void appendDetectionFields(StringBuilder sb, AprilTagDetection d) {
        boolean cluster = d instanceof AprilTagClusterDetection;
        boolean single = d instanceof AprilTagSingleDetection;
        String name = null;
        int id = -1;
        int percent = 0;
        boolean meta = false;
        float margin = 0;
        int hamming = 0;

        if (cluster) {
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            percent = c.percentClusterFound;
            meta = c.metadata != null;
            name = meta ? c.metadata.name : null;
        } else if (single) {
            AprilTagSingleDetection s = (AprilTagSingleDetection) d;
            id = s.id;
            margin = s.decisionMargin;
            hamming = s.hamming;
            meta = s.metadata != null;
            name = meta ? s.metadata.name : null;
        }

        sb.append('{');
        AprilTagConfig.field(sb, "kind", cluster ? "cluster" : "single").append(',');
        if (name == null) {
            sb.append("\"name\":null,");
        } else {
            AprilTagConfig.field(sb, "name", name).append(',');
        }
        AprilTagConfig.field(sb, "id", (double) id).append(',');
        sb.append("\"ids\":[");
        boolean firstId = true;
        if (single) {
            sb.append(id);
        } else if (cluster) {
            for (Integer memberId : clusterMemberIds(
                    ((AprilTagClusterDetection) d).metadata)) {
                if (!firstId) {
                    sb.append(',');
                }
                firstId = false;
                sb.append(memberId);
            }
        }
        sb.append("],");
        AprilTagConfig.field(sb, "meta", meta).append(',');
        AprilTagConfig.field(sb, "scorable", AprilTagTargeting.isScorable(d, config)).append(',');
        AprilTagConfig.field(sb, "percent", (double) percent).append(',');
        AprilTagConfig.field(sb, "margin", (double) margin, 1).append(',');
        AprilTagConfig.field(sb, "hamming", (double) hamming).append(',');
        // No pose for this tag. Send nulls so it still shows up.
        AprilTagConfig.field(sb, "hasPose", d.ftcPose != null).append(',');
        AprilTagConfig.field(sb, "range", d.ftcPose == null ? Double.NaN : d.ftcPose.range, 1).append(',');
        AprilTagConfig.field(sb, "bearing", d.ftcPose == null ? Double.NaN : d.ftcPose.bearing, 1).append(',');
        AprilTagConfig.field(sb, "elevation", d.ftcPose == null ? Double.NaN : d.ftcPose.elevation, 1).append(',');
        AprilTagConfig.field(sb, "x", d.ftcPose == null ? Double.NaN : d.ftcPose.x, 1).append(',');
        AprilTagConfig.field(sb, "y", d.ftcPose == null ? Double.NaN : d.ftcPose.y, 1).append(',');
        AprilTagConfig.field(sb, "z", d.ftcPose == null ? Double.NaN : d.ftcPose.z, 1).append(',');
        AprilTagConfig.field(sb, "pitch", d.ftcPose == null ? Double.NaN : d.ftcPose.pitch, 1).append(',');
        AprilTagConfig.field(sb, "roll", d.ftcPose == null ? Double.NaN : d.ftcPose.roll, 1).append(',');
        AprilTagConfig.field(sb, "yaw", d.ftcPose == null ? Double.NaN : d.ftcPose.yaw, 1);
        sb.append('}');
    }

    private static String describe(AprilTagDetection d) {
        if (d instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection c = (AprilTagClusterDetection) d;
            return String.format(
                    Locale.US, "cluster %s IDs %s  %d%% visible  roll %.0f deg  range %.1f in",
                    c.metadata == null ? "?" : c.metadata.name,
                    clusterMemberIds(c.metadata),
                    c.percentClusterFound,
                    c.ftcPose == null ? Double.NaN : c.ftcPose.roll,
                    c.ftcPose == null ? Double.NaN : c.ftcPose.range
            );
        }
        if (d instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection s = (AprilTagSingleDetection) d;
            return String.format(
                    Locale.US, "single ID %d (%s)  margin %.0f  range %.1f in",
                    s.id, s.metadata == null ? "no metadata" : s.metadata.name,
                    s.decisionMargin,
                    s.ftcPose == null ? Double.NaN : s.ftcPose.range
            );
        }
        return "unknown detection type";
    }
}