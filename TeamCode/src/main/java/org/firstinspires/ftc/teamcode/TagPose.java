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
 *   4. solve()    camera heading from the line between the 2 tags, camera x/y from both tags
 *
 * Units: mm and radians. Field: origin = HIVE center on the floor, +y = blue, heading 0 = +x, CCW positive.
 */
@Configurable
public class TagPose {

    // ---------------- Tunables (live in Panels: TagPose) ----------------
    public static double CAMERA_HEIGHT_MM = 289.082; // lens above the floor
    public static double CAMERA_PITCH_DEG = 58.178;  // lens tilted UP from HORIZONTAL (measured)
    // Camera space +x is RIGHT; we want +left. Bench check: tag moves to camera's left -> "left" goes UP.
    public static double SIDE_SIGN = -1;
    public static int TAGS_USED = 2;                 // closest N tags used per frame
    // The 2 tags must be at least this far apart on the field (mm) to trust a heading from them
    public static double MIN_TAG_SPREAD_MM = 80;

    /** One HIVE tag in this frame. */
    public static class Seen {
        public final HiveTag tag;
        public final double forward, left, height; // mm, from the lens, leveled (height = above the floor)
        public final double area;                  // % of the image: bigger = closer
        public final double lensDistance;          // mm, straight line lens -> tag
        public HiveTag.Position spot;              // where it is on the field (high or low)

        Seen(HiveTag tag, double forward, double left, double height, double area, double lensDistance) {
            this.tag = tag;
            this.forward = forward;
            this.left = left;
            this.height = height;
            this.area = area;
            this.lensDistance = lensDistance;
        }
    }

    // ---------------- This frame ----------------
    private List<Seen> seen = new ArrayList<>();
    private List<Seen> used = new ArrayList<>();

    // Result of the last solve()
    public double cameraX, cameraY, cameraHeading; // mm, mm, rad (field)
    public boolean headingFromTags;                // true = heading came from 2 tags, false = from the fallback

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
            Seen s = new Seen(tag, level[0], level[1], level[2], f.getTargetArea(),
                    Math.sqrt(c.x * c.x + c.y * c.y + c.z * c.z));
            s.spot = pickSpot(tag, s.height);
            seen.add(s);
        }

        // Closest first (biggest in the image), keep TAGS_USED of them
        used.addAll(seen);
        used.sort((a, b) -> Double.compare(b.area, a.area));
        if (used.size() > TAGS_USED) used = new ArrayList<>(used.subList(0, TAGS_USED));
    }

    /**
     * Step 4. Where the camera is and which way it faces, on the field.
     * @param fallbackHeading camera heading to use if 2 tags can't give one (Pinpoint heading + turret angle)
     * @return false if no tags were used this frame
     */
    public boolean solve(double fallbackHeading) {
        if (used.isEmpty()) return false;

        // Heading: the line A->B points one way on the field and another way in the camera's view.
        // The difference is which way the camera faces.
        headingFromTags = false;
        cameraHeading = fallbackHeading;
        if (used.size() >= 2) {
            Seen a = used.get(0), b = used.get(1);
            double fieldDx = b.spot.x - a.spot.x, fieldDy = b.spot.y - a.spot.y;
            if (Math.hypot(fieldDx, fieldDy) >= MIN_TAG_SPREAD_MM) {
                double onField = Math.atan2(fieldDy, fieldDx);
                double inCamera = Math.atan2(b.left - a.left, b.forward - a.forward);
                cameraHeading = localizer.normalize(onField - inCamera);
                headingFromTags = true;
            }
        }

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
        // TODO(human): return tag.high or tag.low based on the measured height
        return tag.high;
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

    /** Straight-line lens -> tag distance (mm), averaged over these tag IDs in view, or -1 if none. */
    public double lensDistanceTo(int[] tagIds) {
        double total = 0;
        int count = 0;
        for (Seen s : seen) {
            for (int id : tagIds) {
                if (s.tag.id == id) {
                    total += s.lensDistance;
                    count++;
                }
            }
        }
        return count == 0 ? -1 : total / count;
    }

    public List<Seen> seenTags() { return seen; }
    public List<Seen> usedTags() { return used; }
}
