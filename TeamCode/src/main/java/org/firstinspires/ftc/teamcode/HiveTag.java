package org.firstinspires.ftc.teamcode;

/**
 * One AprilTag on a HIVE CELL. Each CELL tips like a seesaw, so every tag has two possible spots:
 * HIGH (its CELL is tilted up) and LOW (its CELL is tilted down).
 *
 * IDs: BIOBUZZ Competition Manual, Section 9.9 (36h11 family, 3.25 in / 82.55 mm tags).
 * Positions: our CAD table (per-CELL x/z, per-tag y).
 *
 * Units: MILLIMETERS, origin = center of the HIVE on the floor, +y = blue, +z up.
 */
public class HiveTag {

    /** A spot on the field (mm). */
    public static class Position {
        public final double x, y, z;

        public Position(double x, double y, double z) {
            this.x = x;
            this.y = y;
            this.z = z;
        }
    }

    public final int id;
    public final Position high; // where the tag is when its CELL is tilted UP
    public final Position low;  // where the tag is when its CELL is tilted DOWN

    public HiveTag(int id, Position high, Position low) {
        this.id = id;
        this.high = high;
        this.low = low;
    }

    // ---------------- The 16 tags ----------------
    // Values from our CAD table (mm). Field axes: origin = center of the HIVE on the floor,
    // +y = blue side, -y = red side, +z up. The field is 180-degree ROTATIONALLY symmetric:
    // red score is at +x, blue score is at -x.
    //
    // Tipping moves a tag up/down (z) AND slides it in x. y never changes.
    // Every tag in one CELL shares the same x and z, so each CELL is one Cell below.
    private static class Cell {
        final double xHigh, zHigh, xLow, zLow;

        Cell(double xHigh, double zHigh, double xLow, double zLow) {
            this.xHigh = xHigh;
            this.zHigh = zHigh;
            this.xLow = xLow;
            this.zLow = zLow;
        }
    }

    //                                          x high    z high    x low    z low
    private static final Cell RED_SCORE     = new Cell( 334.14, 1261.77,  295.40, 902.89);
    private static final Cell RED_AUDIENCE  = new Cell(-333.27, 1263.73, -296.65, 904.65);
    private static final Cell BLUE_AUDIENCE = new Cell( 333.07, 1238.83,  297.69, 906.09); // TODO: z high is ~23 mm below the others, double-check in CAD
    private static final Cell BLUE_SCORE    = new Cell(-334.85, 1260.12, -295.07, 902.46);

    private static HiveTag tag(int id, Cell cell, double y) {
        return new HiveTag(id,
                new Position(cell.xHigh, y, cell.zHigh),
                new Position(cell.xLow,  y, cell.zLow));
    }

    // Red score CELL
    public static final HiveTag TAG_30 = tag(30, RED_SCORE, -488.77);
    public static final HiveTag TAG_31 = tag(31, RED_SCORE, -393.52);
    public static final HiveTag TAG_32 = tag(32, RED_SCORE, -253.82);
    public static final HiveTag TAG_33 = tag(33, RED_SCORE, -158.57);

    // Red audience CELL
    public static final HiveTag TAG_34 = tag(34, RED_AUDIENCE, -158.57);
    public static final HiveTag TAG_35 = tag(35, RED_AUDIENCE, -253.82);
    public static final HiveTag TAG_36 = tag(36, RED_AUDIENCE, -393.52);
    public static final HiveTag TAG_37 = tag(37, RED_AUDIENCE, -488.77);

    // Blue audience CELL
    public static final HiveTag TAG_38 = tag(38, BLUE_AUDIENCE, 158.95);
    public static final HiveTag TAG_39 = tag(39, BLUE_AUDIENCE, 254.20);
    public static final HiveTag TAG_40 = tag(40, BLUE_AUDIENCE, 393.90);
    public static final HiveTag TAG_41 = tag(41, BLUE_AUDIENCE, 489.15);

    // Blue score CELL
    public static final HiveTag TAG_42 = tag(42, BLUE_SCORE, 489.15);
    public static final HiveTag TAG_43 = tag(43, BLUE_SCORE, 393.90);
    public static final HiveTag TAG_44 = tag(44, BLUE_SCORE, 254.20);
    public static final HiveTag TAG_45 = tag(45, BLUE_SCORE, 158.95);

    public static final HiveTag[] ALL = {
            TAG_30, TAG_31, TAG_32, TAG_33, TAG_34, TAG_35, TAG_36, TAG_37,
            TAG_38, TAG_39, TAG_40, TAG_41, TAG_42, TAG_43, TAG_44, TAG_45
    };

    /** The tag with this ID, or null if it isn't one of the 16 HIVE tags. */
    public static HiveTag byId(int id) {
        for (HiveTag tag : ALL) {
            if (tag.id == id) return tag;
        }
        return null;
    }
}
