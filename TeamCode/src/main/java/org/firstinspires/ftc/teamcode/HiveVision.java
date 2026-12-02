package org.firstinspires.ftc.teamcode;

import android.os.SystemClock;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;
import org.firstinspires.ftc.teamcode.Helper.RobustAverager;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Everything the Limelight tells us about the HIVE. No field map, no MegaTag, no Pinpoint.
 *
 * Each frame:
 *   1. Measure every HIVE tag relative to the lens with getTargetPoseCameraSpace(), then turn it into
 *      (forward, left, height above the floor) ourselves using CAMERA_PITCH_DEG and CAMERA_HEIGHT_MM.
 *      So the Limelight UI's camera-pose ("MegaTag setup") numbers don't matter at all.
 *      This is straight from the image, so it's right even for tags the field map would have wrong.
 *   2. Average each tag's height (outliers removed) to decide if it's HIGH, LOW or TIPPING.
 *   3. "Lock on" to the 2-3 biggest tags that are settled HIGH or LOW. Only those are used to localize,
 *      at the spot HiveTag says they're at (high or low).
 *
 * Then the caller asks for:
 *   cameraPosition(heading) -> where the camera is on the field (needs a heading, like MegaTag2 does)
 *   cameraHeading()         -> which way the camera faces, from the line between 2 locked tags
 *
 * Units: mm and radians, FTC field coordinates.
 */
public class HiveVision {

    // ---------------- Tunables ----------------
    // Measured heights (mm, from the camera on the robot) for a cell tipped HIGH / LOW.
    // These replace HiveTag's CAD z values for state checks, since the camera measures ~240 mm higher.
    public static double MEASURED_HIGH_MM = 1500;
    public static double MEASURED_LOW_MM = 1000;
    // An averaged height within this of MEASURED_HIGH_MM / MEASURED_LOW_MM counts as HIGH / LOW (mm)
    public static double HEIGHT_TOLERANCE = 75;
    // Clean height readings averaged per tag before its state updates
    public static int HEIGHT_FRAMES = 50;
    public static double HEIGHT_MIN_SPREAD = 20; // mm, see RobustAverager
    // Change between two height averages (mm) that counts as rising / falling
    public static double TIPPING_MIN_MOVE = 5;
    // How many tags to localize off of at once
    public static int MAX_LOCKED_TAGS = 3;
    // Two tags need to be at least this far apart (mm) to measure heading from them
    public static double MIN_HEADING_BASELINE = 80;
    // Lens height above the floor (mm) and how far the lens is tilted UP from horizontal (deg).
    // When the turret turns, neither of these changes, so they're all we need to get height + flat distance.
    public static double CAMERA_HEIGHT_MM = 290;
    public static double CAMERA_PITCH_DEG = 45;
    // Camera space +x points RIGHT (Limelight docs). We want +left, so flip it.
    // Check on the bench: move a tag to the camera's left, "left" should go UP. If not, set to +1.
    public static double SIDE_SIGN = -1;

    public enum State { UNKNOWN, HIGH, LOW, TIPPING }

    /** One HIVE tag as seen in this frame. */
    public static class SeenTag {
        public final HiveTag tag;
        public final double forward, left, height; // mm, relative to the camera (height is above the floor)
        public final double area;                  // % of the image, bigger = closer
        public final double tz;                    // mm, Limelight camera-space z: straight out of the lens
        public final double lensDistance;          // mm, straight-line lens -> tag (sqrt(tx^2 + ty^2 + tz^2))
        public HiveTag.Position fieldPos;          // where it really is (high or low), set when locked

        SeenTag(HiveTag tag, double forward, double left, double height, double area, double tz, double lensDistance) {
            this.tag = tag;
            this.tz = tz;
            this.lensDistance = lensDistance;
            this.forward = forward;
            this.left = left;
            this.height = height;
            this.area = area;
        }
    }

    // ---------------- Per-tag memory (survives frames where the tag isn't seen) ----------------
    private final Map<Integer, RobustAverager> heightAverager = new HashMap<>();
    private final Map<Integer, State> state = new HashMap<>();
    private final Map<Integer, Integer> direction = new HashMap<>();   // +1 rising, -1 falling, 0 still
    private final Map<Integer, Double> lastAverage = new HashMap<>();
    private final Map<Integer, Long> lastUpdateMs = new HashMap<>();

    // ---------------- This frame ----------------
    private List<SeenTag> seen = new ArrayList<>();
    private List<SeenTag> locked = new ArrayList<>();

    /** Call once per NEW Limelight frame. Passing null (no new frame) clears this frame's tags. */
    public void update(LLResult frame) {
        seen = new ArrayList<>();
        locked = new ArrayList<>();
        if (frame == null) return;

        for (FiducialResult fiducial : frame.getFiducialResults()) {
            HiveTag tag = HiveTag.byId(fiducial.getFiducialId());
            if (tag == null) continue; // not a HIVE tag

            // 1. Measure in camera space (x right, y down, z straight out of the lens), then level it out
            Position c = fiducial.getTargetPoseCameraSpace().getPosition().toUnit(DistanceUnit.MM);
            double[] level = cameraToLevel(c.x, c.y, c.z);
            double lensDistance = Math.sqrt(c.x * c.x + c.y * c.y + c.z * c.z);
            SeenTag s = new SeenTag(tag, level[0], level[1], level[2], fiducial.getTargetArea(), c.z, lensDistance);
            seen.add(s);

            // 2. Height average -> HIGH / LOW / TIPPING
            updateState(s);

            // 3. Lock on only if it's settled AND this frame's height agrees (catches a tip that just started)
            State st = stateOf(tag.id);
            if (st == State.HIGH && near(s.height, MEASURED_HIGH_MM)) s.fieldPos = tag.high;
            else if (st == State.LOW && near(s.height, MEASURED_LOW_MM)) s.fieldPos = tag.low;
            else continue;
            locked.add(s);
        }

        // Keep the biggest (closest, most accurate) few
        locked.sort((a, b) -> Double.compare(b.area, a.area));
        if (locked.size() > MAX_LOCKED_TAGS) locked = new ArrayList<>(locked.subList(0, MAX_LOCKED_TAGS));
    }

    /**
     * Where the CAMERA is on the field (mm), or null if no tags are locked.
     * Same idea as MegaTag2: trust the given heading, solve only for x and y.
     *   camera = (tag's field spot) - (camera->tag vector, turned into field directions)
     * With 2-3 tags we take the median, so one bad tag can't drag it off.
     *
     * @param cameraHeading which way the camera faces on the field (rad) = robot heading + turret angle
     */
    public double[] cameraPosition(double cameraHeading) {
        if (locked.isEmpty()) return null;

        List<Double> xs = new ArrayList<>();
        List<Double> ys = new ArrayList<>();
        for (SeenTag s : locked) {
            double[] toTag = localizer.rotate(s.forward, s.left, cameraHeading);
            xs.add(s.fieldPos.x - toTag[0]);
            ys.add(s.fieldPos.y - toTag[1]);
        }
        return new double[]{RobustAverager.median(xs), RobustAverager.median(ys)};
    }

    /**
     * Which way the CAMERA faces on the field (rad), from 2 locked tags, or null if there aren't 2
     * far enough apart. The line from tag A to tag B points one way in the camera's view and another
     * way on the field; the difference between those two directions is the camera's heading.
     */
    public Double cameraHeading() {
        SeenTag a = null, b = null;
        double best = MIN_HEADING_BASELINE;
        for (int i = 0; i < locked.size(); i++) {
            for (int j = i + 1; j < locked.size(); j++) {
                SeenTag p = locked.get(i), q = locked.get(j);
                double apart = Math.hypot(q.fieldPos.x - p.fieldPos.x, q.fieldPos.y - p.fieldPos.y);
                if (apart >= best) {
                    best = apart;
                    a = p;
                    b = q;
                }
            }
        }
        if (a == null) return null;

        double inCamera = Math.atan2(b.left - a.left, b.forward - a.forward);
        double onField = Math.atan2(b.fieldPos.y - a.fieldPos.y, b.fieldPos.x - a.fieldPos.x);
        return localizer.normalize(onField - inCamera);
    }

    /**
     * Straight-line distance from the lens to these tags (mm), averaged over the ones seen this frame,
     * or -1 if none are in view. Raw camera measurement: no pitch, no Pinpoint, no HIGH/LOW needed.
     */
    public double lensDistanceTo(int[] tagIds) {
        double total = 0;
        int count = 0;
        for (SeenTag s : seen) {
            for (int id : tagIds) {
                if (s.tag.id == id) {
                    total += s.lensDistance;
                    count++;
                }
            }
        }
        return count == 0 ? -1 : total / count;
    }

    /** Same, but the average camera-space TZ (mm), or -1. */
    public double tzTo(int[] tagIds) {
        double total = 0;
        int count = 0;
        for (SeenTag s : seen) {
            for (int id : tagIds) {
                if (s.tag.id == id) {
                    total += s.tz;
                    count++;
                }
            }
        }
        return count == 0 ? -1 : total / count;
    }

    // ---------------- What the rest of the code reads ----------------
    public List<SeenTag> seenTags()   { return seen; }
    public List<SeenTag> lockedTags() { return locked; }

    public State stateOf(int tagId)      { return state.getOrDefault(tagId, State.UNKNOWN); }
    public int directionOf(int tagId)    { return direction.getOrDefault(tagId, 0); }
    public long lastUpdateMs(int tagId)  { return lastUpdateMs.getOrDefault(tagId, -1L); }
    /** How many clean height readings this tag has toward its next average. */
    public int heightCount(int tagId) {
        RobustAverager avg = heightAverager.get(tagId);
        return avg == null ? 0 : avg.count();
    }

    // ---------------- Inside ----------------
    private void updateState(SeenTag s) {
        int id = s.tag.id;
        RobustAverager avg = heightAverager.get(id);
        if (avg == null) {
            avg = new RobustAverager(HEIGHT_FRAMES, HEIGHT_MIN_SPREAD);
            heightAverager.put(id, avg);
        }
        avg.add(s.height);
        if (!avg.isReady()) return;

        double height = avg.average();
        avg.clear();

        if (near(height, MEASURED_HIGH_MM))     state.put(id, State.HIGH);
        else if (near(height, MEASURED_LOW_MM)) state.put(id, State.LOW);
        else                                    state.put(id, State.TIPPING);

        Double last = lastAverage.put(id, height); // put() hands back the old value
        int dir = 0;
        if (last != null && Math.abs(height - last) >= TIPPING_MIN_MOVE) dir = height > last ? 1 : -1;
        direction.put(id, dir);
        lastUpdateMs.put(id, SystemClock.elapsedRealtime());
    }

    /**
     * Camera space -> {forward, left, height above floor} (mm), for a lens tilted UP by CAMERA_PITCH_DEG.
     *   Straight out of the lens (z) points forward AND up:      z * (cos p, sin p)
     *   Image "down" (y) points down AND a little forward:       y * (sin p, -cos p)
     * Example: tag straight ahead of the lens (x = y = 0) at z = 1000, p = 31.8:
     *   forward = 850, height = 290 + 527 = 817.
     */
    public static double[] cameraToLevel(double x, double y, double z) {
        double p = Math.toRadians(CAMERA_PITCH_DEG);
        double forward = z * Math.cos(p) + y * Math.sin(p);
        double up      = z * Math.sin(p) - y * Math.cos(p);
        return new double[]{forward, SIDE_SIGN * x, CAMERA_HEIGHT_MM + up};
    }

    private static boolean near(double height, double target) {
        return Math.abs(height - target) <= HEIGHT_TOLERANCE;
    }
}
