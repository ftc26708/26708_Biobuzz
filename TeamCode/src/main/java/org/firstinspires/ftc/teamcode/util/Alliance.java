package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

/**
 * Which alliance the robot is on, and how that turns our coordinates into the real field.
 *
 * <p>Every pose in this project is written from our own driver's point of view: x is the distance
 * from our alliance wall, y runs to the driver's left, and our hive is at x = 58. The field looks the
 * same after half a turn, so those numbers are right for both alliances and the OpModes do not need
 * blue versions.
 *
 * <p>The hive tags are the exception. They say where the robot is on the real field, so they have to
 * be turned to match whichever wall we are standing at.
 */
public enum Alliance {
    RED(1), BLUE(-1);

    /** Middle of the field, half of the 141.5 in between the walls. */
    private static final double CENTER = 70.75;

    // The real field has its origin in the middle, x toward the audience and y toward blue. Red's x
    // is that y, and red's y is that x backwards. Blue is the same thing turned half way around.
    private final int sign;

    Alliance(int sign) {
        this.sign = sign;
    }

    /** From our coordinates to the real field. */
    public Pose toField(Pose ours) {
        return new Pose(
                sign * (CENTER - ours.y()),
                sign * (ours.x() - CENTER),
                ours.heading() + sign * Math.PI / 2);
    }

    /** From the real field to our coordinates. */
    public Pose fromField(Pose field) {
        return new Pose(
                CENTER + sign * field.y(),
                CENTER - sign * field.x(),
                field.heading() - sign * Math.PI / 2);
    }
}
