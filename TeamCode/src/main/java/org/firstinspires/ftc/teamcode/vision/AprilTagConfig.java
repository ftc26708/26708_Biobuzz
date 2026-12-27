package org.firstinspires.ftc.teamcode.vision;

import org.json.JSONException;
import org.json.JSONObject;

/**
 * The dashboard settings. The web server writes them, and the OpMode loop applies anything that
 * touches the camera when a dirty flag is set.
 */
public class AprilTagConfig {

    public static final String[] RES_NAMES = {"640 x 480", "1280 x 720", "800 x 600", "1280 x 800"};
    public static final int[] RES_W = {640, 1280, 800, 1280};
    public static final int[] RES_H = {480, 720, 600, 800};

    /** AUTO tries both until the camera streams. */
    public static final int STREAM_AUTO = 0;
    public static final int STREAM_YUY2 = 1;
    public static final int STREAM_MJPEG = 2;
    public static final String[] STREAM_NAMES = {"AUTO", "YUY2", "MJPEG"};

    /** UNCHANGED never touches the camera. */
    public static final String FOCUS_UNCHANGED = "UNCHANGED";
    public static final String FOCUS_AUTO = "AUTO";
    public static final String FOCUS_CONTINUOUS = "CONTINUOUS";
    public static final String FOCUS_FIXED = "FIXED";
    public static final String FOCUS_INFINITY = "INFINITY";
    public static final String FOCUS_MACRO = "MACRO";
    public static final String[] FOCUS_MODES = {FOCUS_UNCHANGED, FOCUS_AUTO, FOCUS_CONTINUOUS,
            FOCUS_FIXED, FOCUS_INFINITY, FOCUS_MACRO};
    /** Leaves the focus length alone. */
    public static final double FOCUS_LENGTH_UNCHANGED = -1;

    public static final long EXPOSURE_AUTO = -1;
    public static final int GAIN_UNCHANGED = -1;
    public static final float DECIMATION_MIN = 1f;
    public static final float DECIMATION_MAX = 4f;
    public static final String POSE_SOLVER_DEFAULT = "OPENCV_ITERATIVE";

    /** WEBCAM uses the SDK. LIMELIGHT reads what the camera worked out itself. */
    public static final String MODE_WEBCAM = "WEBCAM";
    public static final String MODE_LIMELIGHT = "LIMELIGHT";
    public static final String[] MODES = {MODE_WEBCAM, MODE_LIMELIGHT};

    public volatile String cameraName = "Webcam 1";
    public volatile String cameraMode = MODE_WEBCAM;
    /** Name in the Driver Station configuration. */
    public volatile String limelightName = "limelight";
    /** 1 to 120 Hz. */
    public volatile int limelightPollHz = 100;
    /** Set this if the camera is not at limelight.local. Empty uses the SDK address. */
    public volatile String limelightHost = "";
    /** Pipeline slot (0-9) to hold the camera on, or -1 to leave it as it is. */
    public volatile int limelightPipeline = -1;
    /**
     * Tag id to name, like {"1":"R_HIVE"}. A Limelight sends no names and the alliance rule needs
     * them.
     */
    public volatile String tagNames = "{}";
    /** A button press, not a setting. The loop clears it. */
    public volatile boolean pushTagSize = false;
    /** Index into {@link #RES_W} and {@link #RES_H}. 1280x720 works on every webcam we know of. */
    public volatile int resolution = 1;
    /** Higher is faster but misses small tags. */
    public volatile float decimation = 1f;
    public volatile long exposureUs = EXPOSURE_AUTO;
    public volatile int gain = GAIN_UNCHANGED;
    public volatile int streamFormat = STREAM_AUTO;
    /** Fixed lenses like the Arducam OV9281 have no focus modes at all. */
    public volatile String focusMode = FOCUS_CONTINUOUS;
    /** Manual focus length for {@link #FOCUS_FIXED}; -1 leaves it alone. */
    public volatile double focusLength = FOCUS_LENGTH_UNCHANGED;
    /** Tag side length in inches. Hive tags are 3.25. */
    public volatile double tagSizeIn = 3.25;
    public volatile double fovDeg = 65.0;
    /** Set RED or BLUE for a match. ANY targets every tag. */
    public volatile String alliance = "ANY";
    public volatile double maxRollDeg = 90.0;
    public volatile int minClusterPercent = 0;
    public volatile float minDecisionMargin = 0f;
    public volatile String poseSolver = POSE_SOLVER_DEFAULT;
    /** Does nothing now, kept so older pages can still send it. */
    public volatile boolean showUnscorable = true;
    public volatile boolean liveView = false;
    /**
     * For a camera mounted upside down. Webcam frames are rotated before detection, Limelight
     * numbers are corrected in {@link LimelightBridge}.
     */
    public volatile boolean flipUpsideDown = false;

    /**
     * Where the active camera sits on the robot, in inches and degrees from the robot center.
     * The relocalizer is only as good as these numbers.
     */
    public volatile double camForwardIn = 0;
    public volatile double camLeftIn = 0;
    public volatile double camUpIn = 0;
    public volatile double camYawDeg = 0;
    public volatile double camPitchDeg = 0;

    /** Pitch of an upright cell's tag cluster. Calibrate it from the dashboard. */
    public volatile double hiveBaselinePitchDeg = 0.0;
    public volatile double hiveTippedThresholdDeg = 25.0;

    private boolean dirty = true;
    private volatile java.util.Map<Integer, String> tagNameCache = null;
    private String lastTagNames = null;

    /** Applies only the keys that are present. */
    public synchronized void applyJson(String body) {
        if (body == null || body.isEmpty()) {
            return;
        }
        try {
            JSONObject o = new JSONObject(body);
            if (o.has("cameraName"))
                cameraName = o.getString("cameraName").trim();
            if (o.has("cameraMode"))
                cameraMode = normalizeMode(o.getString("cameraMode"));
            if (o.has("limelightName"))
                limelightName = o.getString("limelightName").trim();
            if (o.has("limelightPollHz")) {
                limelightPollHz = clampInt(o.getInt("limelightPollHz"), 1, 120);
            }
            if (o.has("limelightHost")) {
                limelightHost = sanitizeHost(o.getString("limelightHost"));
            }
            if (o.has("limelightPipeline")) {
                limelightPipeline = clampInt(o.getInt("limelightPipeline"), -1, 9);
            }
            if (o.has("tagNames")) {
                // Can arrive as an object or as text. Only keep it if it parses.
                Object t = o.get("tagNames");
                String s = (t instanceof JSONObject) ? t.toString() : String.valueOf(t);
                if (isJsonObject(s)) {
                    tagNames = s;
                    tagNameCache = null;
                }
            }
            if (o.has("pushTagSize") && o.getBoolean("pushTagSize")) {
                pushTagSize = true;
            }
            if (o.has("resolution"))
                resolution = clampInt(o.getInt("resolution"), 0, RES_W.length - 1);
            if (o.has("decimation"))
                decimation = (float) o.getDouble("decimation");
            if (o.has("tagSizeIn"))
                tagSizeIn = clamp(o.getDouble("tagSizeIn"), 0.1, 48.0);
            if (o.has("fovDeg"))
                fovDeg = clamp(o.getDouble("fovDeg"), 20.0, 170.0);
            if (o.has("exposureUs"))
                exposureUs = o.getLong("exposureUs");
            if (o.has("gain"))
                gain = o.getInt("gain");
            if (o.has("streamFormat"))
                streamFormat = clampInt(o.getInt("streamFormat"), STREAM_AUTO, STREAM_MJPEG);
            if (o.has("focusMode"))
                focusMode = normalizeFocusMode(o.getString("focusMode"));
            if (o.has("focusLength")) {
                double fl = o.getDouble("focusLength");
                focusLength = (fl < 0 || Double.isNaN(fl) || Double.isInfinite(fl))
                        ? FOCUS_LENGTH_UNCHANGED : fl;
            }
            if (o.has("alliance"))
                alliance = o.getString("alliance").toUpperCase();
            if (o.has("maxRollDeg"))
                maxRollDeg = o.getDouble("maxRollDeg");
            if (o.has("minClusterPercent"))
                minClusterPercent = clampInt(o.getInt("minClusterPercent"), 0, 100);
            if (o.has("minDecisionMargin"))
                minDecisionMargin = (float) o.getDouble("minDecisionMargin");
            if (o.has("poseSolver"))
                poseSolver = o.getString("poseSolver");
            if (o.has("showUnscorable"))
                showUnscorable = o.getBoolean("showUnscorable");
            if (o.has("liveView"))
                liveView = o.getBoolean("liveView");
            if (o.has("flipUpsideDown"))
                flipUpsideDown = o.getBoolean("flipUpsideDown");
            if (o.has("camForwardIn"))
                camForwardIn = clamp(o.getDouble("camForwardIn"), -24, 24);
            if (o.has("camLeftIn"))
                camLeftIn = clamp(o.getDouble("camLeftIn"), -24, 24);
            if (o.has("camUpIn"))
                camUpIn = clamp(o.getDouble("camUpIn"), 0, 48);
            if (o.has("camYawDeg"))
                camYawDeg = clamp(o.getDouble("camYawDeg"), -180, 180);
            if (o.has("camPitchDeg"))
                camPitchDeg = clamp(o.getDouble("camPitchDeg"), -90, 90);
            if (o.has("hiveBaselinePitchDeg"))
                hiveBaselinePitchDeg = o.getDouble("hiveBaselinePitchDeg");
            if (o.has("hiveTippedThresholdDeg")) {
                hiveTippedThresholdDeg = Math.max(1.0, o.getDouble("hiveTippedThresholdDeg"));
            }
            dirty = true;
        } catch (JSONException ignored) {
            // A bad request should not stop the OpMode.
        }
    }

    /** True once after a change. */
    public synchronized boolean consumeDirty() {
        boolean d = dirty;
        dirty = false;
        return d;
    }

    public synchronized boolean consumePushTagSize() {
        boolean b = pushTagSize;
        pushTagSize = false;
        return b;
    }

    public void setMount(double forwardIn, double leftIn, double upIn, double yawDeg,
                         double pitchDeg) {
        camForwardIn = forwardIn;
        camLeftIn = leftIn;
        camUpIn = upIn;
        camYawDeg = yawDeg;
        camPitchDeg = pitchDeg;
    }

    /** Changes whenever any mount number does. */
    public String mountKey() {
        return camForwardIn + "/" + camLeftIn + "/" + camUpIn + "/" + camYawDeg + "/" + camPitchDeg;
    }

    public void resetToDefaults() {
        AprilTagConfig d = new AprilTagConfig();
        cameraName = d.cameraName;
        cameraMode = d.cameraMode;
        limelightName = d.limelightName;
        limelightPollHz = d.limelightPollHz;
        limelightHost = d.limelightHost;
        limelightPipeline = d.limelightPipeline;
        tagNames = d.tagNames;
        tagNameCache = null;
        pushTagSize = false;
        resolution = d.resolution;
        decimation = d.decimation;
        exposureUs = d.exposureUs;
        gain = d.gain;
        streamFormat = d.streamFormat;
        focusMode = d.focusMode;
        focusLength = d.focusLength;
        tagSizeIn = d.tagSizeIn;
        fovDeg = d.fovDeg;
        alliance = d.alliance;
        maxRollDeg = d.maxRollDeg;
        minClusterPercent = d.minClusterPercent;
        minDecisionMargin = d.minDecisionMargin;
        poseSolver = d.poseSolver;
        showUnscorable = d.showUnscorable;
        liveView = d.liveView;
        flipUpsideDown = d.flipUpsideDown;
        setMount(d.camForwardIn, d.camLeftIn, d.camUpIn, d.camYawDeg, d.camPitchDeg);
        hiveBaselinePitchDeg = d.hiveBaselinePitchDeg;
        hiveTippedThresholdDeg = d.hiveTippedThresholdDeg;
        dirty = true;
    }

    public String toJson() {
        StringBuilder sb = new StringBuilder(384);
        sb.append('{');
        field(sb, "cameraName", cameraName).append(',');
        field(sb, "cameraMode", cameraMode).append(',');
        field(sb, "limelightName", limelightName).append(',');
        field(sb, "limelightPollHz", (double) limelightPollHz).append(',');
        field(sb, "limelightHost", limelightHost).append(',');
        field(sb, "limelightPipeline", (double) limelightPipeline).append(',');
        sb.append("\"tagNames\":").append(isJsonObject(tagNames) ? tagNames : "{}").append(',');
        field(sb, "resolution", (double) resolution).append(',');
        field(sb, "decimation", decimation, 1).append(',');
        field(sb, "exposureUs", (double) exposureUs).append(',');
        field(sb, "gain", (double) gain).append(',');
        field(sb, "streamFormat", (double) streamFormat).append(',');
        field(sb, "focusMode", focusMode).append(',');
        field(sb, "focusLength", focusLength, 3).append(',');
        field(sb, "tagSizeIn", tagSizeIn, 2).append(',');
        field(sb, "fovDeg", fovDeg, 1).append(',');
        field(sb, "alliance", alliance).append(',');
        field(sb, "maxRollDeg", maxRollDeg, 1).append(',');
        field(sb, "minClusterPercent", (double) minClusterPercent).append(',');
        field(sb, "minDecisionMargin", minDecisionMargin, 1).append(',');
        field(sb, "poseSolver", poseSolver).append(',');
        field(sb, "showUnscorable", showUnscorable).append(',');
        field(sb, "liveView", liveView).append(',');
        field(sb, "flipUpsideDown", flipUpsideDown).append(',');
        field(sb, "camForwardIn", camForwardIn, 2).append(',');
        field(sb, "camLeftIn", camLeftIn, 2).append(',');
        field(sb, "camUpIn", camUpIn, 2).append(',');
        field(sb, "camYawDeg", camYawDeg, 1).append(',');
        field(sb, "camPitchDeg", camPitchDeg, 1).append(',');
        field(sb, "hiveBaselinePitchDeg", hiveBaselinePitchDeg, 1).append(',');
        field(sb, "hiveTippedThresholdDeg", hiveTippedThresholdDeg, 1);
        sb.append('}');
        return sb.toString();
    }

    /**
     * True when the pitch has moved more than {@code thresholdDeg} from upright. The tags are on
     * the bottom of the cell, so they tip with it.
     */
    public static boolean isTipped(double pitchDeg, double baselinePitchDeg, double thresholdDeg) {
        if (Double.isNaN(pitchDeg) || Double.isInfinite(pitchDeg)) {
            return false;
        }
        return Math.abs(pitchDeg - baselinePitchDeg) > Math.abs(thresholdDeg);
    }

    public boolean isLimelight() {
        return MODE_LIMELIGHT.equals(cameraMode);
    }

    public static String normalizeMode(String raw) {
        String m = raw == null ? "" : raw.trim().toUpperCase(java.util.Locale.US);
        for (String known : MODES) {
            if (known.equals(m)) {
                return known;
            }
        }
        return MODE_WEBCAM;
    }

    /** Turns a pasted "https://limelight.local:5801/" into just the host. */
    static String sanitizeHost(String raw) {
        if (raw == null) {
            return "";
        }
        String s = raw.trim().replaceFirst("(?i)^https?://", "");
        int slash = s.indexOf('/');
        if (slash >= 0) {
            s = s.substring(0, slash);
        }
        if (s.matches(".*:\\d{1,5}$")) {
            s = s.replaceAll(":\\d{1,5}$", "");
        }
        s = s.trim();
        return s.length() > 64 ? s.substring(0, 64) : s;
    }

    static boolean isJsonObject(String s) {
        if (s == null) {
            return false;
        }
        try {
            new JSONObject(s);
            return true;
        } catch (JSONException e) {
            return false;
        }
    }

    /** {@link #tagNames} as a map. */
    public synchronized java.util.Map<Integer, String> tagNameMap() {
        String raw = tagNames == null ? "{}" : tagNames;
        if (tagNameCache != null && raw.equals(lastTagNames)) {
            return tagNameCache;
        }
        java.util.Map<Integer, String> parsed = new java.util.TreeMap<>();
        try {
            JSONObject o = new JSONObject(raw);
            for (java.util.Iterator<String> it = o.keys(); it.hasNext();) {
                String k = it.next();
                try {
                    parsed.put(Integer.valueOf(k.trim()), o.getString(k));
                } catch (NumberFormatException | JSONException ignored) {
                    // not an id
                }
            }
        } catch (JSONException ignored) {
            // it was checked when it was stored
        }
        tagNameCache = parsed;
        lastTagNames = raw;
        return parsed;
    }

    public String tagName(int id) {
        String n = tagNameMap().get(id);
        return n == null || n.isEmpty() ? null : n;
    }

    public static StringBuilder field(StringBuilder sb, String key, String value) {
        sb.append('"').append(key).append("\":");
        if (value == null) {
            sb.append("null");
        } else {
            sb.append('"').append(escape(value)).append('"');
        }
        return sb;
    }

    public static StringBuilder field(StringBuilder sb, String key, double value) {
        return field(sb, key, value, 0);
    }

    public static StringBuilder field(StringBuilder sb, String key, double value, int decimals) {
        sb.append('"').append(key).append("\":");
        if (Double.isNaN(value) || Double.isInfinite(value)) {
            sb.append("null");
        } else if (decimals <= 0) {
            sb.append(Math.round(value));
        } else {
            sb.append(String.format(java.util.Locale.US, "%." + decimals + "f", value));
        }
        return sb;
    }

    public static StringBuilder field(StringBuilder sb, String key, boolean value) {
        sb.append('"').append(key).append("\":").append(value);
        return sb;
    }

    static String escape(String s) {
        StringBuilder sb = new StringBuilder(s.length() + 8);
        for (int i = 0; i < s.length(); i++) {
            char c = s.charAt(i);
            switch (c) {
                case '"' :
                    sb.append("\\\"");
                    break;
                case '\\' :
                    sb.append("\\\\");
                    break;
                case '\n' :
                    sb.append("\\n");
                    break;
                case '\r' :
                    sb.append("\\r");
                    break;
                case '\t' :
                    sb.append("\\t");
                    break;
                default :
                    if (c < 0x20) {
                        sb.append(String.format(java.util.Locale.US, "\\u%04x", (int) c));
                    } else {
                        sb.append(c);
                    }
            }
        }
        return sb.toString();
    }

    public static String normalizeFocusMode(String raw) {
        String m = raw == null ? "" : raw.trim().toUpperCase(java.util.Locale.US);
        for (String known : FOCUS_MODES) {
            if (known.equals(m)) {
                return known;
            }
        }
        return FOCUS_UNCHANGED;
    }

    /**
     * Resolution and format pairs to try, best first, as {@code [resolutionIndex, format]}.
     *
     * <p>No single pair works on every webcam. Arducam global shutter cameras only do 640x480 in
     * MJPEG, and Logitechs can run out of USB bandwidth at 720p in YUY2. So AUTO starts with MJPEG
     * at the size asked for, then the other format, then sizes that work almost everywhere.
     */
    public static java.util.List<int[]> streamLadder(int res, int fmt) {
        int wantRes = clampInt(res, 0, RES_W.length - 1);
        int wantFmt = clampInt(fmt, STREAM_AUTO, STREAM_MJPEG);
        int preferred = wantFmt == STREAM_YUY2 ? STREAM_YUY2 : STREAM_MJPEG;
        int other = preferred == STREAM_MJPEG ? STREAM_YUY2 : STREAM_MJPEG;
        java.util.List<int[]> out = new java.util.ArrayList<>();
        addCombo(out, wantRes, preferred);
        addCombo(out, wantRes, other);
        addCombo(out, 1, STREAM_MJPEG);
        addCombo(out, 1, STREAM_YUY2);
        addCombo(out, 0, STREAM_MJPEG);
        addCombo(out, 2, STREAM_MJPEG);
        addCombo(out, 3, STREAM_MJPEG);
        addCombo(out, 3, STREAM_YUY2);
        return out;
    }

    private static void addCombo(java.util.List<int[]> out, int res, int fmt) {
        for (int[] c : out) {
            if (c[0] == res && c[1] == fmt) {
                return;
            }
        }
        out.add(new int[]{res, fmt});
    }

    private static int clampInt(int v, int lo, int hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    private static double clamp(double v, double lo, double hi) {
        if (Double.isNaN(v) || Double.isInfinite(v)) {
            return lo;
        }
        return Math.max(lo, Math.min(hi, v));
    }
}