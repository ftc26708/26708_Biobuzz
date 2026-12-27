package org.firstinspires.ftc.teamcode.vision;

/** Ball colors. The thresholds are in the pipeline, since they depend on the lighting. */
public enum BallColor {

    YELLOW(0xFFFFEB3B),
    RED(0xFFF44336),
    BLUE(0xFF2196F3);

    public final int argb;

    BallColor(int argb) {
        this.argb = argb;
    }
}