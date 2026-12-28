package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;

public class WebcamConstants {

    // Where the lens sits, measured from the robot center. The relocalizer needs these, so
    // measure them. You can also tune them live on the dashboard and copy the result here.
    // If the camera pivots, write its real angle to YAW or PITCH every loop. Values you write stay
    // until the Robot Controller app restarts, so set them in init too.
    public static DistanceUnit DISTANCE_UNIT = DistanceUnit.CM;
    public static AngleUnit ANGLE_UNIT = AngleUnit.DEGREES;

    public static double X = 0.0;      // right
    public static double Y = 0.0;      // forward
    public static double Z = 0.0;      // up from the tiles

    public static long ACQUISITION_TIME = 0;

    public static double YAW = 0.0;    // turned left
    public static double PITCH = 0.0;  // tilted up
    public static double ROLL = 0.0;

    public static String CAMERA_NAME = "Webcam 1";

    public static int RES_X = 640;
    public static int RES_Y = 480;
    public static Size CAMERA_RESOLUTION = new Size(640, 480);

    // Try YUY2 if this one gives you a black picture.
    public static VisionPortal.StreamFormat STREAM_FORMAT = VisionPortal.StreamFormat.MJPEG;

    /** The mount as {@link HiveRelocalizer} wants it: {forward, left, up} in inches, {yaw, pitch}. */
    public static double[] mount() {
        return new double[] {DISTANCE_UNIT.toInches(Y), -DISTANCE_UNIT.toInches(X),
                DISTANCE_UNIT.toInches(Z), ANGLE_UNIT.toDegrees(YAW), ANGLE_UNIT.toDegrees(PITCH)};
    }
}
