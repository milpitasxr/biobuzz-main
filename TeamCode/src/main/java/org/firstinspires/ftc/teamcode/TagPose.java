package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

import java.util.ArrayList;
import java.util.List;

/**
 * Where the LIMELIGHT CAMERA is on the field, from the 2 closest AprilTags in one frame.
 * Knows nothing about the turret, the robot or the Pinpoint: the localizer does camera -> turret -> robot.
 *
 * Per frame:
 *   1. measure()  every HIVE tag: getTargetPoseCameraSpace() (x right, y down, z out of the lens)
 *                 -> level it with the lens pitch + height -> forward, left, height above floor (mm)
 *   2. pickSpot() which of the tag's two field spots (HIGH / LOW) it's at, from the measured height
 *   3. keep the 2 CLOSEST tags (biggest target area)
 *   4. solve()    camera x/y from the tags, using the heading it is given (Pinpoint + turret)
 *
 * Units: mm and radians. Field: origin = HIVE center on the floor, +y = blue, heading 0 = +x, CCW positive.
 */
@Configurable
public class TagPose {

    // ---------------- Tunables (live in Panels: TagPose) ----------------
    public static double CAMERA_HEIGHT_MM = 293; // lens above the floor
    public static double CAMERA_PITCH_DEG = 45;  // lens tilted UP from HORIZONTAL (measured)
    // Camera space +x is RIGHT; we want +left. Bench check: tag moves to camera's left -> "left" goes UP.
    public static double SIDE_SIGN = -1;
    public static int TAGS_USED = 2;                 // closest N tags used per frame
    // true = only localize off the 4 tags of the CELL we're aiming at (localizer.TARGET). The turret points
    // the camera at that CELL, so any other ID is a misread or a tag seen through/around the HIVE.
    public static boolean ONLY_TARGET_TAGS = true;

    /** One HIVE tag in this frame. */
    public static class Seen {
        public final HiveTag tag;
        public final double forward, left, height; // mm, from the lens, leveled (height = above the floor)
        public final double area;                  // % of the image: bigger = closer
        public HiveTag.Position spot;              // where it is on the field (high or low)

        Seen(HiveTag tag, double forward, double left, double height, double area) {
            this.tag = tag;
            this.forward = forward;
            this.left = left;
            this.height = height;
            this.area = area;
        }
    }

    // ---------------- This frame ----------------
    private List<Seen> seen = new ArrayList<>();
    private List<Seen> used = new ArrayList<>();

    // Result of the last solve()
    public double cameraX, cameraY, cameraHeading; // mm, mm, rad (field). Heading = what solve() was given.

    /** Step 1-3. Pass null when there's no new frame (clears everything). */
    public void update(LLResult frame) {
        seen = new ArrayList<>();
        used = new ArrayList<>();
        if (frame == null) return;

        for (FiducialResult f : frame.getFiducialResults()) {
            HiveTag tag = HiveTag.byId(f.getFiducialId());
            if (tag == null) continue; // not a HIVE tag

            Position c = f.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.MM);
            double[] level = cameraToLevel(c.x, c.y, c.z);
            Seen s = new Seen(tag, level[0], level[1], level[2], f.getTargetArea());
            s.spot = pickSpot(tag, s.height);
            seen.add(s);
        }

        // Closest first (biggest in the image), keep TAGS_USED of them. "seen" keeps every tag for telemetry.
        for (Seen s : seen) {
            if (!ONLY_TARGET_TAGS || isTargetTag(s.tag.id)) used.add(s);
        }
        used.sort((a, b) -> Double.compare(b.area, a.area));
        if (used.size() > TAGS_USED) used = new ArrayList<>(used.subList(0, TAGS_USED));
    }

    /**
     * Step 4. Where the camera is on the field. Heading is NOT measured from tags: it's given.
     * @param cameraHeading camera heading on the field (rad) = Pinpoint heading + turret angle
     * @return false if no tags were used this frame
     */
    public boolean solve(double cameraHeading) {
        if (used.isEmpty()) return false;
        this.cameraHeading = cameraHeading;

        // Position: camera = tag's field spot - (camera->tag, turned into field directions). Average the tags.
        double sumX = 0, sumY = 0;
        for (Seen s : used) {
            double[] toTag = localizer.rotate(s.forward, s.left, cameraHeading);
            sumX += s.spot.x - toTag[0];
            sumY += s.spot.y - toTag[1];
        }
        cameraX = sumX / used.size();
        cameraY = sumY / used.size();
        return true;
    }

    /**
     * Which of the tag's two field spots it's at, from the height measured THIS frame.
     * @param height measured height of the tag above the floor (mm)
     */
    static HiveTag.Position pickSpot(HiveTag tag, double height) {
        // Whichever spot's CAD height is closer to what we measured. HIGH and LOW are ~360 mm apart,
        // so the camera's height error (tens of mm) can't flip it unless pitch/height are badly off.
        double toHigh = Math.abs(height - tag.high.z);
        double toLow  = Math.abs(height - tag.low.z);
        return (toHigh <= toLow) ? tag.high : tag.low;
    }

    /**
     * Camera space -> {forward, left, height above floor} (mm), for a lens tilted UP by CAMERA_PITCH_DEG.
     *   z (straight out of the lens) points forward AND up:  z * (cos p, sin p)
     *   y (image down) points down AND a little forward:     y * (sin p, -cos p)
     */
    public static double[] cameraToLevel(double x, double y, double z) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double forward = z * Math.cos(p) + y * Math.sin(p);
        double up      = z * Math.sin(p) - y * Math.cos(p);
        return new double[]{forward, SIDE_SIGN * x, CAMERA_HEIGHT_MM + up};
    }


    private static boolean isTargetTag(int id) {
        for (int t : localizer.TARGET.tagIds) if (t == id) return true;
        return false;
    }

    public List<Seen> seenTags() { return seen; }
    public List<Seen> usedTags() { return used; }
}
