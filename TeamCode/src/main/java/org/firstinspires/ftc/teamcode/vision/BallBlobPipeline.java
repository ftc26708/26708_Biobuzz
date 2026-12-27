package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;
import android.graphics.Paint;
import android.graphics.RectF;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.opencv.core.MatOfPoint;
import org.opencv.core.Rect;
import org.opencv.imgproc.Imgproc;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Base for a color blob ball detector. {@link #findBlobs} looks for the balls, this class does the
 * rest: color conversion, handing the list to the OpMode, and drawing the boxes.
 *
 * <p>Add it to the portal like an AprilTag processor. Both can run at once.
 */
public abstract class BallBlobPipeline implements VisionProcessor {

    private final Mat rgb = new Mat();
    private final List<MatOfPoint> contours = new ArrayList<>();
    private final Mat hierarchy = new Mat();
    private final Paint boxPaint = new Paint();
    private final Paint textPaint = new Paint();
    private final RectF box = new RectF();

    /** Replaced, never edited, since two threads use it. */
    private volatile List<BallBlob> balls = Collections.emptyList();
    private volatile String lastError = "";

    protected BallBlobPipeline() {
        boxPaint.setStyle(Paint.Style.STROKE);
        boxPaint.setStrokeWidth(3f);
        textPaint.setStyle(Paint.Style.FILL);
        textPaint.setTextSize(24f);
    }

    /** Blobs from the newest frame, largest first. Never null. */
    public List<BallBlob> getBalls() {
        return balls;
    }

    public List<BallBlob> getBalls(BallColor color) {
        List<BallBlob> matches = new ArrayList<>();
        for (BallBlob ball : balls) {
            if (ball.color == color) {
                matches.add(ball);
            }
        }
        return matches;
    }

    public String error() {
        return lastError;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (frame == null || frame.empty()) {
            return null;
        }
        List<BallBlob> found = new ArrayList<>();
        try {
            // Frames arrive as RGBA.
            if (frame.channels() == 4) {
                Imgproc.cvtColor(frame, rgb, Imgproc.COLOR_RGBA2RGB);
            } else {
                frame.copyTo(rgb);
            }
            findBlobs(rgb, found);
            Collections.sort(found, (a, b) -> Double.compare(b.area, a.area));
            balls = Collections.unmodifiableList(found);
            lastError = "";
        } catch (Throwable e) {
            // Keep the last good list.
            lastError = "vision: " + e;
        }
        return null;
    }

    /** Finds the balls in one frame. The Mat is reused, so do not hold on to it. */
    protected abstract void findBlobs(Mat input, List<BallBlob> out);

    /**
     * Turns a mask into blobs within the limits. Fill is the share of the bounding box (0 to 1)
     * and aspect is width over height.
     *
     * <p>Releases {@code mask}, or it would leak memory every frame.
     */
    protected void blobsFromMask(Mat mask, BallColor color,
                                 double minArea, double maxArea,
                                 double minAspect, double maxAspect,
                                 double minFill, double maxFill,
                                 List<BallBlob> out) {
        contours.clear();
        try {
            Imgproc.findContours(mask, contours, hierarchy,
                    Imgproc.RETR_EXTERNAL, Imgproc.CHAIN_APPROX_SIMPLE);
            for (MatOfPoint contour : contours) {
                Rect bound = Imgproc.boundingRect(contour);
                double area = Imgproc.contourArea(contour);
                contour.release();
                if (bound.width <= 0 || bound.height <= 0) {
                    continue;
                }
                double aspect = (double) bound.width / bound.height;
                double fill = area / ((double) bound.width * bound.height);
                if (area < minArea || area > maxArea) {
                    continue;
                }
                if (aspect < minAspect || aspect > maxAspect) {
                    continue;
                }
                if (fill < minFill || fill > maxFill) {
                    continue;
                }
                out.add(new BallBlob(color, area, bound, aspect, fill));
            }
        } finally {
            contours.clear();
            mask.release();
        }
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                            Object userContext) {
        for (BallBlob ball : balls) {
            box.set(ball.left * scaleBmpPxToCanvasPx,
                    ball.top * scaleBmpPxToCanvasPx,
                    (ball.left + ball.width) * scaleBmpPxToCanvasPx,
                    (ball.top + ball.height) * scaleBmpPxToCanvasPx);
            boxPaint.setColor(ball.color.argb);
            textPaint.setColor(ball.color.argb);
            canvas.drawRect(box, boxPaint);
            String label = String.format(Locale.US, "%s %.0fpx", ball.color, ball.area);
            canvas.drawText(label, box.left, Math.max(box.top - 6f, 20f), textPaint);
        }
    }
}