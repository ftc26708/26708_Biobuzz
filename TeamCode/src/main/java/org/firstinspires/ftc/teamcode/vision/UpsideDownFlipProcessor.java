package org.firstinspires.ftc.teamcode.vision;

import android.graphics.Canvas;

import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Core;
import org.opencv.core.Mat;

/**
 * Turns every frame the right way up while {@code config.flipUpsideDown} is on. Without this an
 * upside-down camera reads every tag as rolled 180 degrees and mixes up left and right.
 *
 * <p>Has to be the first processor in the portal, so the others get the turned frame.
 */
public class UpsideDownFlipProcessor implements VisionProcessor {

    private final AprilTagConfig config;
    /** OpenCV cannot rotate a frame onto itself. */
    private final Mat rotated = new Mat();

    public UpsideDownFlipProcessor(AprilTagConfig config) {
        this.config = config;
    }

    @Override
    public void init(int width, int height, CameraCalibration calibration) {
    }

    @Override
    public Object processFrame(Mat frame, long captureTimeNanos) {
        if (frame != null && !frame.empty() && config != null && config.flipUpsideDown) {
            Core.rotate(frame, rotated, Core.ROTATE_180);
            rotated.copyTo(frame);
        }
        return null;
    }

    @Override
    public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                            float scaleBmpPxToCanvasPx, float scaleCanvasDensity,
                            Object userContext) {
    }
}