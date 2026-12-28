package org.firstinspires.ftc.teamcode.vision;

/**
 * Where the Limelight sits on the robot. Same layout as {@link WebcamConstants}: centimeters and
 * degrees from the robot center. The relocalizer needs these, so measure them.
 *
 * <p>If the camera pivots, write its real angle to {@link #YAW} or {@link #PITCH} every loop, before
 * you call the relocalizer. Values you write stay until the Robot Controller app restarts, so set
 * them in init too.
 */
public class LimelightConstants {

    public static double X = 14.064730;      // right
    public static double Y = -0.494135;      // forward
    public static double Z = 27.589651;      // up from the tiles

    public static double YAW = 180.0;    // turned left
    public static double PITCH = 70.0;  // tilted up

    /** The mount as {@link HiveRelocalizer} wants it: {forward, left, up} in inches, {yaw, pitch}. */
    public static double[] mount() {
        return new double[] {Y / 2.54, -X / 2.54, Z / 2.54, YAW, PITCH};
    }
}
