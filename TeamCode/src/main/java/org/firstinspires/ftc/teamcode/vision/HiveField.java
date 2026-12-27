package org.firstinspires.ftc.teamcode.vision;

/**
 * Where the 16 hive tags are on a BIOBUZZ field, in inches.
 *
 * <p>Origin is the center of the field on top of the tiles. +X points at the audience, +Y at the
 * blue alliance, +Z up. A heading of 0 faces the audience and turns counter-clockwise.
 *
 * <p>The SDK lists every hive cluster at (0, 0, 0) because the hives tip, so these come from the
 * official field CAD (am-5850) and manual figures 9-15 and 9-17. Each hive rests in one of two
 * positions, so each tag has two possible spots about 14 in apart in height.
 */
public final class HiveField {

    public static final int FIRST_ID = 30;
    public static final int LAST_ID = 45;

    private static final double HIVE_Y = 12.75;
    private static final double UP_X = 13.11;
    private static final double UP_Z = 49.80;
    private static final double DOWN_X = 11.61;
    private static final double DOWN_Z = 35.52;

    /** Tag centers along the sticker, measured from its middle. */
    private static final double[] ALONG = {-6.5, -2.75, 2.75, 6.5};

    private HiveField() {
    }

    public static boolean isHiveTag(int id) {
        return id >= FIRST_ID && id <= LAST_ID;
    }

    public static boolean isRed(int id) {
        return id < 38;
    }

    /** True for 34-41, the two cells on the audience side. */
    public static boolean isAudienceSide(int id) {
        return id >= 34 && id <= 41;
    }

    /** Center of a tag as {x, y, z}, with its cell tipped up (open to score in) or down. */
    public static double[] tag(int id, boolean cellUp) {
        int slot = (id - FIRST_ID) % 4;
        // Seen from above, the scoring side stickers read right to left.
        double along = isAudienceSide(id) ? ALONG[slot] : -ALONG[slot];
        double side = isAudienceSide(id) ? 1 : -1;
        return new double[] {
                side * (cellUp ? UP_X : DOWN_X),
                (isRed(id) ? -HIVE_Y : HIVE_Y) + along,
                cellUp ? UP_Z : DOWN_Z};
    }

    /** Which way the printed face points, as a unit vector. */
    public static double[] facing(int id, boolean cellUp) {
        double side = isAudienceSide(id) ? 1 : -1;
        return new double[] {side * (cellUp ? 0.5 : -0.5), 0, -Math.sqrt(0.75)};
    }
}