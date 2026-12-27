package org.firstinspires.ftc.teamcode.vision;

import android.util.Size;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;

public class WebcamConstants {

    // Where the lens sits, measured from the robot center. The relocalizer needs these, so
    // measure them. You can also tune them live on the dashboard and copy the result here.
    public static final DistanceUnit DISTANCE_UNIT = DistanceUnit.CM;
    public static final AngleUnit ANGLE_UNIT = AngleUnit.DEGREES;

    public static final double X = 0.0;      // right
    public static final double Y = 0.0;      // forward
    public static final double Z = 0.0;      // up from the tiles

    public static final long ACQUISITION_TIME = 0;

    public static final double YAW = 0.0;    // turned left
    public static final double PITCH = 0.0;  // tilted up
    public static final double ROLL = 0.0;

    public static final String CAMERA_NAME = "Webcam 1";

    public static final int RES_X = 640;
    public static final int RES_Y = 480;
    public static final Size CAMERA_RESOLUTION = new Size(640, 480);

    // Try YUY2 if this one gives you a black picture.
    public static final VisionPortal.StreamFormat STREAM_FORMAT = VisionPortal.StreamFormat.MJPEG;

}