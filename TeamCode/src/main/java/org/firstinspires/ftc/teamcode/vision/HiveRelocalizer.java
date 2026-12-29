package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.function.Supplier;

/**
 * Works out where the robot is on the field by looking at the hive tags, while it drives.
 *
 * <pre>
 *   reloc.odometry(System.nanoTime(), x, y, heading);   // every loop
 *   reloc.see(frameNanos, sightings);                   // every loop, repeats are ignored
 *   double[] fix = reloc.takeFix(1.0);                  // {x, y, heading} when odometry is off
 *   if (fix != null) follower.setPose(...);
 * </pre>
 *
 * <p>Odometry can start anywhere, there is no pose to reset. Two or more tags of a cell are
 * enough to find x, y and heading from nothing. After that a single tag keeps it honest.
 * Positions are inches in the {@link HiveField} frame, headings are radians.
 *
 * <p>The camera may pivot. Its mount is read on every {@link #odometry} call, and each frame uses the
 * mount from the moment it was taken.
 *
 * <p>Inside is a small Kalman filter. Odometry moves the pose, each camera frame pulls it back.
 */
public class HiveRelocalizer {

    /** What the numbers passed to {@link #odometry} really measure. */
    public enum Odometry {
        /** Wheels or pods plus a gyro. */
        FULL,
        /** Only a gyro. Leave x and y at 0 and the camera supplies the position. */
        HEADING_ONLY,
        /** Nothing. Everything comes from the camera. */
        NONE
    }

    /** One tag as the camera sees it: inches out from the lens, to its left, and above it. */
    public static final class Sighting {
        final int id;
        final double forward, left, up;

        public Sighting(int id, double forward, double left, double up) {
            this.id = id;
            this.forward = forward;
            this.left = left;
            this.up = up;
        }

        double range() {
            return Math.sqrt(forward * forward + left * left + up * up);
        }
    }

    /** A sighting matched to its spot on the field. */
    private static final class Match {
        final Sighting s;
        final double[] tag;
        final double rx, ry;    // tag from the robot's center: ahead, left

        Match(Sighting s, double[] tag, double rx, double ry) {
            this.s = s;
            this.tag = tag;
            this.rx = rx;
            this.ry = ry;
        }
    }

    private static final double MAX_RANGE = 130;
    /** The two resting heights are 14 in apart, so this tells them apart and drops a mid-swing hive. */
    private static final double HEIGHT_TOLERANCE = 5.0;
    /** Two tags closer together than this say too little about heading to start from. */
    private static final double MIN_BASELINE = 5.0;

    // How far to trust one frame. The angles come from pixels and are good, the range is not.
    private static final double BEARING_SIGMA = Math.toRadians(0.5);
    private static final double ELEVATION_SIGMA = Math.toRadians(1.0);
    private static final double RANGE_SIGMA = 0.5;
    private static final double RANGE_SIGMA_PER_IN = 0.015;

    private static final int LOCK_FRAMES = 6;
    private static final int REJECTS_TO_RELOCK = 8;
    private static final double SAME_FRAME_NANOS = 4e6;
    private static final long HISTORY_NANOS = 1_000_000_000L;
    private static final long NEW_LOOK_NANOS = 500_000_000L;

    private final Supplier<double[]> mount;
    private final Odometry source;

    // {nanos, x, y, heading, then the camera's forward, left, up, yaw, pitch}
    private final ArrayDeque<double[]> history = new ArrayDeque<>();
    private long historyStart;

    // Where the camera sat when the current frame was taken. Inches and radians.
    private double camForward;
    private double camLeft;
    private double camUp;
    private double camYaw;
    private double camPitch;

    // The estimate: a field pose, the odometry reading it belongs to, and how unsure it is.
    private double[] pose;
    private double[] anchor;
    private double[][] cov;
    private long lastFrame = Long.MIN_VALUE;
    private long lastGood = Long.MIN_VALUE;
    private int frames;
    private int rejects;
    private boolean located;
    private boolean untaken;

    // Where odometry alone would have had us since the tags last came into view.
    private double[] beforePose;
    private double[] beforeAnchor;
    private int lookFrames;
    private double correction;
    private int corrections;

    private double[] visionOnly;
    private List<double[]> used = Collections.emptyList();
    private String status = "looking for hive tags";

    /**
     * @param mount where the camera is right now, as {forward, left, up, yaw, pitch}: inches from
     *              the point odometry tracks, then degrees turned left and tilted up. Pass
     *              {@code LimelightConstants::mount} or {@code WebcamConstants::mount}.
     */
    public HiveRelocalizer(Supplier<double[]> mount, Odometry source) {
        this.mount = mount;
        this.source = source;
    }

    /** Feed the raw odometry pose. Radians, counter-clockwise positive. */
    public void odometry(long nanos, double x, double y, double heading) {
        if (history.isEmpty()) {
            historyStart = nanos;
        }
        double[] cam = mount.get();
        history.addLast(new double[] {nanos - historyStart, x, y, heading, cam[0], cam[1], cam[2],
                Math.toRadians(cam[3]), Math.toRadians(cam[4])});
        while (history.size() > 2 && nanos - historyStart - history.peekFirst()[0] > HISTORY_NANOS) {
            history.removeFirst();
        }
    }

    /** Tell it where the robot is, if you happen to know. Not needed when it can see a cell. */
    public void setPose(double x, double y, double heading) {
        if (history.isEmpty()) {
            return;
        }
        start(new double[] {x, y, heading}, latest(), 4, Math.toRadians(3), 0, 0);
        frames = LOCK_FRAMES;
        located = true;
    }

    /**
     * Use one camera frame.
     *
     * @param frameNanos when the picture was taken, on the {@link #odometry} clock. The robot has
     *                   moved since, and this is what lets it be used at speed.
     * @return true when the frame was used
     */
    public boolean see(long frameNanos, List<Sighting> sightings) {
        if (history.isEmpty() || (lastFrame != Long.MIN_VALUE
                && frameNanos - lastFrame < SAME_FRAME_NANOS)) {
            return false;
        }
        double[] odo = odometryAt(frameNanos);
        camForward = odo[4];
        camLeft = odo[5];
        camUp = odo[6];
        camYaw = odo[7];
        camPitch = odo[8];
        List<Match> matches = match(sightings);
        if (matches.isEmpty()) {
            used = Collections.emptyList();
            return false;
        }
        double dt = lastFrame == Long.MIN_VALUE ? 0 : (frameNanos - lastFrame) / 1e9;
        lastFrame = frameNanos;

        if (pose == null) {
            return begin(matches, odo, frameNanos);
        }

        predict(odo, dt);
        dropOutliers(matches);
        double[] seen = position(matches, pose[2]);
        double off = Math.hypot(seen[0] - pose[0], seen[1] - pose[1]);
        if (off > Math.max(6, 4 * Math.sqrt(cov[0][0] + cov[1][1]))) {
            return disagree(matches, odo, frameNanos, off);
        }
        rejects = 0;

        if (lastGood == Long.MIN_VALUE || frameNanos - lastGood > NEW_LOOK_NANOS) {
            beforePose = pose.clone();
            beforeAnchor = anchor.clone();
            lookFrames = 0;
        }
        for (Match m : matches) {
            correct(m, matches.size());
        }
        accepted(matches, frameNanos);
        score(seen);
        return true;
    }

    /** Where the robot is right now as {x, y, heading}, or null until the tags have placed it. */
    public double[] pose() {
        return located ? carry(pose, anchor, latest()) : null;
    }

    /**
     * The pose to hand to your follower, or null when it is already within {@code minInches} or
     * {@code minDegrees}. Only call this if you then set the follower to it, because from here on
     * {@link #odometry} is expected to continue from that pose.
     */
    public double[] takeFix(double minInches, double minDegrees) {
        double[] now = pose();
        if (now == null) {
            return null;
        }
        double[] odo = latest();
        if (!untaken && Math.hypot(now[0] - odo[1], now[1] - odo[2]) < minInches
                && Math.abs(wrap(now[2] - odo[3])) < Math.toRadians(minDegrees)) {
            return null;
        }
        untaken = false;
        for (double[] h : history) {
            double[] p = carry(pose, anchor, h);
            h[1] = p[0];
            h[2] = p[1];
            h[3] = p[2];
        }
        if (beforePose != null) {
            beforeAnchor = asOdometry(carry(pose, anchor, beforeAnchor));
        }
        anchor = asOdometry(pose);
        return now;
    }

    /** Forget everything and find the robot again from scratch. */
    public void reset() {
        pose = null;
        located = false;
        frames = 0;
        rejects = 0;
        lookFrames = 0;
        beforePose = null;
        visionOnly = null;
        lastGood = Long.MIN_VALUE;
        used = Collections.emptyList();
        status = "looking for hive tags";
    }

    public boolean isLocated() {
        return located;
    }

    public String status() {
        return status;
    }

    /** Position from the last frame on its own as {x, y}, before any smoothing. */
    public double[] lastVision() {
        return visionOnly;
    }

    /** How far off odometry was the last time the tags came into view. */
    public double lastCorrection() {
        return correction;
    }

    /** How many times the tags moved the robot by an inch or more. */
    public int corrections() {
        return corrections;
    }

    /** The tags behind the last fix, as {id, x, y, z}. */
    public List<double[]> tagsInUse() {
        return used;
    }

    /* ---------------- matching ---------------- */

    private List<Match> match(List<Sighting> sightings) {
        List<Match> out = new ArrayList<>();
        Sighting wrong = null;
        for (Sighting s : sightings) {
            double range = s.range();
            if (!HiveField.isHiveTag(s.id) || !(s.forward > 0) || !(range < MAX_RANGE)) {
                continue;
            }
            double level = s.forward * Math.cos(camPitch) - s.up * Math.sin(camPitch);
            double height = camUp + s.forward * Math.sin(camPitch)
                    + s.up * Math.cos(camPitch);
            double[] up = HiveField.tag(s.id, true);
            double[] down = HiveField.tag(s.id, false);
            double[] tag = Math.abs(height - up[2]) < Math.abs(height - down[2]) ? up : down;
            if (Math.abs(height - tag[2]) > HEIGHT_TOLERANCE) {
                wrong = s;
                continue;
            }
            out.add(new Match(s, tag,
                    camForward + level * Math.cos(camYaw) - s.left * Math.sin(camYaw),
                    camLeft + level * Math.sin(camYaw) + s.left * Math.cos(camYaw)));
        }
        if (out.isEmpty()) {
            status = wrong == null ? (located ? "driving on odometry, no hive tags in view"
                    : "looking for hive tags") : heightProblem(wrong);
        }
        return out;
    }

    /** Usually a wrong mount number, so say which pitch would have made sense. */
    private String heightProblem(Sighting s) {
        double height = camUp + s.forward * Math.sin(camPitch) + s.up * Math.cos(camPitch);
        String fits = "";
        for (boolean cellUp : new boolean[] {false, true}) {
            double rise = HiveField.tag(s.id, cellUp)[2] - camUp;
            double pitch = Math.asin(rise / Math.hypot(s.forward, s.up))
                    - Math.atan2(s.up, s.forward);
            if (!Double.isNaN(pitch)) {
                fits += String.format(Locale.US, "%s%.0f", fits.isEmpty() ? "" : " or ",
                        Math.toDegrees(pitch));
            }
        }
        return String.format(Locale.US, "tag %d looks %.0f in high but hive tags are at 36 or 50, "
                + "check the camera mount%s", s.id, height,
                fits.isEmpty() ? " and tag size" : " (pitch " + fits + " would fit)");
    }

    /** With three or more tags, throw out any that puts the robot somewhere else than the rest do. */
    private void dropOutliers(List<Match> matches) {
        if (matches.size() < 3) {
            return;
        }
        double[] xs = new double[matches.size()];
        double[] ys = new double[matches.size()];
        for (int i = 0; i < xs.length; i++) {
            double[] p = position(Collections.singletonList(matches.get(i)), pose[2]);
            xs[i] = p[0];
            ys[i] = p[1];
        }
        double mx = median(xs);
        double my = median(ys);
        for (int i = xs.length - 1; i >= 0; i--) {
            if (Math.hypot(xs[i] - mx, ys[i] - my) > 4 + 0.05 * matches.get(i).s.range()) {
                matches.remove(i);
            }
        }
    }

    /** Robot position these tags imply for a given heading. */
    private static double[] position(List<Match> matches, double heading) {
        double c = Math.cos(heading);
        double s = Math.sin(heading);
        double x = 0;
        double y = 0;
        for (Match m : matches) {
            x += m.tag[0] - (m.rx * c - m.ry * s);
            y += m.tag[1] - (m.rx * s + m.ry * c);
        }
        return new double[] {x / matches.size(), y / matches.size()};
    }

    /* ---------------- finding the robot from nothing ---------------- */

    /** Lines the seen tags up with the map. Null unless they are spread out and fit it well. */
    private static double[] align(List<Match> matches) {
        int n = matches.size();
        double rx = 0;
        double ry = 0;
        double tx = 0;
        double ty = 0;
        for (Match m : matches) {
            rx += m.rx / n;
            ry += m.ry / n;
            tx += m.tag[0] / n;
            ty += m.tag[1] / n;
        }
        double dot = 0;
        double cross = 0;
        double spread = 0;
        for (Match m : matches) {
            double ax = m.rx - rx;
            double ay = m.ry - ry;
            double bx = m.tag[0] - tx;
            double by = m.tag[1] - ty;
            dot += ax * bx + ay * by;
            cross += ax * by - ay * bx;
            spread = Math.max(spread, 2 * Math.hypot(bx, by));
        }
        if (n < 2 || spread < MIN_BASELINE) {
            return null;
        }
        double heading = Math.atan2(cross, dot);
        double[] at = position(matches, heading);
        for (Match m : matches) {
            double[] alone = position(Collections.singletonList(m), heading);
            if (Math.hypot(alone[0] - at[0], alone[1] - at[1]) > 2 + 0.04 * m.s.range()) {
                return null;
            }
        }
        return new double[] {at[0], at[1], heading, rx, ry, spread};
    }

    private boolean begin(List<Match> matches, double[] odo, long frameNanos) {
        double[] a = align(matches);
        if (a == null) {
            status = "need two or more tags of a cell in view to get started";
            return false;
        }
        double range = Math.hypot(a[3], a[4]);
        double headingSigma = Math.max(Math.toRadians(3), 0.02 * range / a[5]);
        start(new double[] {a[0], a[1], a[2]}, odo, 3, headingSigma, a[3], a[4]);
        accepted(matches, frameNanos);
        visionOnly = new double[] {a[0], a[1]};
        return true;
    }

    /** (rx, ry) is the point the pose was measured from, since a heading error swings about it. */
    private void start(double[] at, double[] odo, double sigma, double headingSigma,
                       double rx, double ry) {
        pose = at;
        anchor = odo;
        double jx = rx * Math.sin(at[2]) + ry * Math.cos(at[2]);
        double jy = -rx * Math.cos(at[2]) + ry * Math.sin(at[2]);
        double h = headingSigma * headingSigma;
        cov = new double[][] {
                {sigma * sigma + jx * jx * h, jx * jy * h, jx * h},
                {jx * jy * h, sigma * sigma + jy * jy * h, jy * h},
                {jx * h, jy * h, h}};
        rejects = 0;
        frames = 0;
        located = false;
        untaken = true;
        beforePose = null;
        lookFrames = 0;
    }

    /** One odd frame is noise. A run of them means odometry is wrong, from a hit or a lift. */
    private boolean disagree(List<Match> matches, double[] odo, long frameNanos, double off) {
        rejects++;
        used = Collections.emptyList();
        status = String.format(Locale.US, "tags say %.0f in from odometry, checking", off);
        if (rejects < REJECTS_TO_RELOCK) {
            return false;
        }
        boolean wasLocated = located;
        double[] a = align(matches);
        double[] at;
        double headingSigma = Math.toRadians(3);
        if (a != null && Math.abs(wrap(a[2] - pose[2])) > Math.toRadians(20)) {
            at = new double[] {a[0], a[1], a[2]};
            headingSigma = Math.toRadians(5);
        } else {
            double[] p = position(matches, pose[2]);
            at = new double[] {p[0], p[1], pose[2]};
        }
        start(at, odo, 3, headingSigma, matches.get(0).rx, matches.get(0).ry);
        frames = wasLocated ? LOCK_FRAMES : 0;
        accepted(matches, frameNanos);
        visionOnly = new double[] {at[0], at[1]};
        correction = off;
        corrections++;
        status = String.format(Locale.US, "moved %.1f in, odometry had slipped", off);
        return true;
    }

    /* ---------------- the filter ---------------- */

    /** Carry the pose along by however far odometry says the robot went. */
    private void predict(double[] odo, double dt) {
        double[] next = carry(pose, anchor, odo);
        double dx = next[0] - pose[0];
        double dy = next[1] - pose[1];
        double turn = Math.abs(wrap(next[2] - pose[2]));
        double[][] f = {{1, 0, -dy}, {0, 1, dx}, {0, 0, 1}};
        double[][] c = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                for (int k = 0; k < 3; k++) {
                    for (int l = 0; l < 3; l++) {
                        c[i][j] += f[i][k] * cov[k][l] * f[j][l];
                    }
                }
            }
        }
        double slip = 0.03 * Math.hypot(dx, dy) + 0.3 * dt;
        double drift = sq(Math.toRadians(0.3)) * (dt + turn);
        if (source != Odometry.FULL) {
            slip = Math.min(sq(60 * dt), sq(100));
        }
        if (source == Odometry.NONE) {
            drift = Math.min(sq(Math.toRadians(90) * dt), sq(Math.PI));
        }
        c[0][0] += slip;
        c[1][1] += slip;
        c[2][2] += drift;
        cov = c;
        pose = next;
        anchor = odo;
    }

    /** What the camera should measure for a tag from a given pose: {bearing, elevation, range}. */
    private double[] expect(double[] at, double[] tag) {
        double c = Math.cos(at[2]);
        double s = Math.sin(at[2]);
        double fx = tag[0] - at[0];
        double fy = tag[1] - at[1];
        double ahead = fx * c + fy * s - camForward;
        double side = -fx * s + fy * c - camLeft;
        double level = ahead * Math.cos(camYaw) + side * Math.sin(camYaw);
        double left = -ahead * Math.sin(camYaw) + side * Math.cos(camYaw);
        double rise = tag[2] - camUp;
        double forward = level * Math.cos(camPitch) + rise * Math.sin(camPitch);
        double up = -level * Math.sin(camPitch) + rise * Math.cos(camPitch);
        return new double[] {Math.atan2(left, forward), Math.atan2(up, forward),
                Math.sqrt(forward * forward + left * left + up * up)};
    }

    private void correct(Match m, int tagsInFrame) {
        double range = m.s.range();
        double[] measured = {Math.atan2(m.s.left, m.s.forward), Math.atan2(m.s.up, m.s.forward),
                range};
        // Pitch and range errors hit every tag in a frame the same way, so four tags do not get
        // to count as four opinions.
        double shared = Math.sqrt(tagsInFrame);
        double[] sigma = {BEARING_SIGMA, ELEVATION_SIGMA * shared,
                (RANGE_SIGMA + RANGE_SIGMA_PER_IN * range) * shared};
        double[] step = {0.01, 0.01, 1e-4};
        for (int k = 0; k < 3; k++) {
            double[] h = new double[3];
            for (int i = 0; i < 3; i++) {
                double[] hi = pose.clone();
                double[] lo = pose.clone();
                hi[i] += step[i];
                lo[i] -= step[i];
                double d = expect(hi, m.tag)[k] - expect(lo, m.tag)[k];
                h[i] = (k < 2 ? wrap(d) : d) / (2 * step[i]);
            }
            double miss = measured[k] - expect(pose, m.tag)[k];
            if (k < 2) {
                miss = wrap(miss);
            }
            double[] ch = new double[3];
            for (int i = 0; i < 3; i++) {
                ch[i] = cov[i][0] * h[0] + cov[i][1] * h[1] + cov[i][2] * h[2];
            }
            double var = h[0] * ch[0] + h[1] * ch[1] + h[2] * ch[2] + sigma[k] * sigma[k];
            for (int i = 0; i < 3; i++) {
                pose[i] += ch[i] / var * miss;
                for (int j = 0; j < 3; j++) {
                    cov[i][j] -= ch[i] * ch[j] / var;
                }
            }
        }
        pose[2] = wrap(pose[2]);
    }

    private void accepted(List<Match> matches, long frameNanos) {
        lastGood = frameNanos;
        frames++;
        lookFrames++;
        List<double[]> tags = new ArrayList<>();
        for (Match m : matches) {
            tags.add(new double[] {m.s.id, m.tag[0], m.tag[1], m.tag[2]});
        }
        used = tags;
        if (!located) {
            located = frames >= LOCK_FRAMES;
            status = located ? "found the robot from the hive tags" : "found tags, settling";
        }
    }

    private void score(double[] seen) {
        visionOnly = seen;
        if (!located || lookFrames < LOCK_FRAMES) {
            return;
        }
        if (source == Odometry.FULL && beforePose != null) {
            double[] alone = carry(beforePose, beforeAnchor, anchor);
            correction = Math.hypot(alone[0] - pose[0], alone[1] - pose[1]);
        } else {
            correction = Math.hypot(seen[0] - pose[0], seen[1] - pose[1]);
        }
        if (lookFrames == LOCK_FRAMES && source == Odometry.FULL && correction >= 1) {
            corrections++;
        }
        status = String.format(Locale.US, "locked on %d tag%s", used.size(),
                used.size() == 1 ? "" : "s");
    }

    /* ---------------- poses ---------------- */

    /** Where the robot ends up in the field when odometry goes from one reading to another. */
    private static double[] carry(double[] from, double[] odoFrom, double[] odoTo) {
        double turn = from[2] - odoFrom[3];
        double dx = odoTo[1] - odoFrom[1];
        double dy = odoTo[2] - odoFrom[2];
        return new double[] {
                from[0] + dx * Math.cos(turn) - dy * Math.sin(turn),
                from[1] + dx * Math.sin(turn) + dy * Math.cos(turn),
                wrap(odoTo[3] + turn)};
    }

    private static double[] asOdometry(double[] p) {
        return new double[] {0, p[0], p[1], p[2]};
    }

    private double[] latest() {
        return history.peekLast().clone();
    }

    private double[] odometryAt(long nanos) {
        double t = nanos - historyStart;
        double[] before = null;
        for (double[] h : history) {
            if (h[0] >= t) {
                if (before == null || h[0] == before[0]) {
                    return h.clone();
                }
                double k = (t - before[0]) / (h[0] - before[0]);
                double[] at = new double[h.length];
                at[0] = t;
                for (int i = 1; i < h.length; i++) {
                    double d = h[i] - before[i];
                    boolean angle = i == 3 || i >= 7;
                    at[i] = before[i] + k * (angle ? wrap(d) : d);
                }
                return at;
            }
            before = h;
        }
        return latest();
    }

    private static double median(double[] v) {
        double[] s = v.clone();
        Arrays.sort(s);
        return (s[(s.length - 1) / 2] + s[s.length / 2]) / 2;
    }

    private static double sq(double v) {
        return v * v;
    }

    private static double wrap(double a) {
        return Math.atan2(Math.sin(a), Math.cos(a));
    }
}
