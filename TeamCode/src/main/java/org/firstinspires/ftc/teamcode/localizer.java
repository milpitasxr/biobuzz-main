package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Helper.RobustAverager;

// Localization + turret aiming for Argon (biobuzz).
//
//   1. CAMERA on the field    TagPose: 2 closest AprilTags (camera-space pose + target area)
//   2. camera -> TURRET -> ROBOT -> WORLD   cameraToRobot(): take out the lens offset (turns with the turret)
//                                          and the turret offset (fixed to the chassis)
//   3. ROBOT POSITION          Pinpoint runs every loop; the camera's robot pose corrects it (averaged)
//   4. AIM                     vector turret axis -> TARGET gives the turret angle and the distance
//
// Goal choice (HIGH/LOW, HiveVision) is NOT used here: TARGET is fixed. That comes back later.
// Units everywhere: MILLIMETERS and RADIANS (heading 0 = facing +x, counterclockwise is positive).
@Configurable
public class localizer {

    // ---------------- Tunables (live in Panels: localizer) ----------------
    public static boolean RED_ALLIANCE = false; // only the Drivetrain uses this right now

    // Pinpoint pod setup (copied from pedro/Constants.java localizerConfig, inches)
    public static double X_POD_OFFSET_IN = 4.025702288770301;
    public static double Y_POD_OFFSET_IN = -2.234779868538924;
    public static GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public static GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    public static GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;

    // Camera corrections to the Pinpoint
    public static int POSE_SAMPLES = 50;                  // clean frames averaged before correcting the Pinpoint
    public static double POSITION_MIN_SPREAD = 30;        // mm, outlier window floor (see RobustAverager)
    public static double HEADING_MIN_SPREAD_DEG = 2;      // deg, outlier window floor
    public static double MAX_POSITION_FIX = 200;          // mm, bigger corrections are ignored
    public static double MAX_HEADING_FIX_DEG = 15;        // deg, bigger corrections are ignored
    public static boolean ALLOW_FIRST_FIX = true;         // the very first correction skips those limits
    public static double MAX_FRAME_AGE_MS = 100;          // ignore Limelight frames older than this

    // Where the turret's spin axis is, from the robot center (mm, +x = robot forward, +y = robot left)
    public static double TURRET_X = 34.519495;
    public static double TURRET_Y = 0;
    // Where the Limelight lens is, from the turret axis, when the turret faces robot forward (mm)
    public static double CAMERA_X = 124.36;
    public static double CAMERA_Y = 0;
    // Lens height and pitch live in TagPose (CAMERA_HEIGHT_MM, CAMERA_PITCH_DEG)
    // The 4 CELLs. x, y = AIM POINT (mm), from our CAD table.
    //                                            x         y      tag IDs
    public static Goal BLUE_SCORE    = new Goal(-492.05,  324.05, 42, 43, 44, 45);
    public static Goal BLUE_AUDIENCE = new Goal( 490.30,  324.05, 38, 39, 40, 41);
    public static Goal RED_SCORE     = new Goal( 490.68, -323.80, 30, 31, 32, 33);
    public static Goal RED_AUDIENCE  = new Goal(-489.79, -323.67, 34, 35, 36, 37);

    // What we aim at. Fixed for now (goal choice is disconnected).
    public static Goal TARGET = BLUE_SCORE;

    /** Something we aim the turret at: an aim point plus the 4 AprilTags on that CELL. */
    public static class Goal {
        public double x, y;  // aim point, mm, field coords
        public int[] tagIds; // every AprilTag on this CELL

        public Goal(double x, double y, int... tagIds) {
            this.x = x;
            this.y = y;
            this.tagIds = tagIds;
        }
    }

    // ---------------- Output (read this from anywhere) ----------------
    // TURRET_ANGLE: robot-relative (rad), DISTANCE: turret axis -> TARGET aim point (mm)
    // LL_DISTANCE:  straight-line lens -> TARGET's tags (mm), -1 when none in view (shooter interpolation)
    public static final int X = 0, Y = 1, HEADING = 2, TURRET_ANGLE = 3, DISTANCE = 4, LL_DISTANCE = 5;
    public double[] output = new double[6];

    // ---------------- Hardware ----------------
    GoBildaPinpointDriver pinpoint;
    Limelight3A limelight;
    public TagPose tags = new TagPose();

    // ---------------- State ----------------
    double turretAngle = 0;       // turret angle relative to robot forward (rad)
    boolean turretSettled = true; // false while the turret is swinging (camera angle less certain)
    public boolean applyLimelightFixes = true; // false = watch only, camera never moves the Pinpoint
    long lastFrameTime = 0;

    // The camera's answer for the ROBOT this frame (for telemetry / checking)
    public boolean cameraPoseValid = false;
    public double cameraRobotX, cameraRobotY, cameraRobotHeading;

    RobustAverager errX = new RobustAverager(POSE_SAMPLES, POSITION_MIN_SPREAD);
    RobustAverager errY = new RobustAverager(POSE_SAMPLES, POSITION_MIN_SPREAD);
    RobustAverager errHeading = new RobustAverager(POSE_SAMPLES, Math.toRadians(HEADING_MIN_SPREAD_DEG));
    boolean positionFixedOnce = false, headingFixedOnce = false;
    double frameShift = 0; // see takeFrameShift()
    public boolean startedFromAuto = false;

    /** @param lime the Limelight, or null to run on the Pinpoint alone */
    public localizer(GoBildaPinpointDriver pin, Limelight3A lime) {
        pinpoint = pin;
        limelight = lime;

        setUpPinpoint();
        if (limelight != null) {
            limelight.pipelineSwitch(0); // AprilTag pipeline
            limelight.start();
        }
    }

    /** Same as update(angle, true). */
    public double[] update(double currentTurretAngle) {
        return update(currentTurretAngle, true);
    }

    /**
     * Call once per loop.
     * @param currentTurretAngle where the turret points right now, relative to robot forward (rad)
     * @param settled            false while the turret is turning: the camera won't correct the pose
     */
    public double[] update(double currentTurretAngle, boolean settled) {
        turretAngle = currentTurretAngle;
        turretSettled = settled;
        double[] pose = getPinpoint();

        // 1. Camera on the field, from the 2 closest tags (new frames only)
        LLResult frame = (limelight == null) ? null : newFrame();
        tags.update(frame);
        cameraPoseValid = false;
        if (frame != null && tags.solve(pose[2] + turretAngle)) {
            // 2. camera -> turret -> robot -> world
            double[] robot = cameraToRobot(tags.cameraX, tags.cameraY, tags.cameraHeading);
            cameraRobotX = robot[0];
            cameraRobotY = robot[1];
            cameraRobotHeading = robot[2];
            cameraPoseValid = true;

            // 3. Correct the Pinpoint with it
            if (turretSettled && applyLimelightFixes) pose = correct(pose, robot, tags.headingFromTags);
        }
        output[X] = pose[0];
        output[Y] = pose[1];
        output[HEADING] = pose[2];

        // 4. Aim: vector from the TURRET AXIS (where we shoot from) to the target's aim point
        double[] turretOffset = rotate(TURRET_X, TURRET_Y, output[HEADING]);
        double dx = TARGET.x - (output[X] + turretOffset[0]);
        double dy = TARGET.y - (output[Y] + turretOffset[1]);
        output[TURRET_ANGLE] = normalize(Math.atan2(dy, dx) - output[HEADING]);
        output[DISTANCE] = Math.hypot(dx, dy);

        // Straight lens -> target tags, for shooter interpolation. Holds between frames.
        if (frame != null || limelight == null) output[LL_DISTANCE] = tags.lensDistanceTo(TARGET.tagIds);

        return output;
    }

    // =====================================================================
    // camera -> turret -> robot -> world
    // =====================================================================

    /**
     * Camera pose on the field -> robot center pose on the field {x, y, heading}.
     *   robot heading = camera heading - turret angle
     *   turret axis   = camera - (lens offset, turned by the CAMERA heading: it spins with the turret)
     *   robot center  = turret axis - (turret offset, turned by the ROBOT heading: bolted to the chassis)
     */
    public double[] cameraToRobot(double cameraX, double cameraY, double cameraHeading) {
        double robotHeading = normalize(cameraHeading - turretAngle);
        double[] lens = rotate(CAMERA_X, CAMERA_Y, cameraHeading);
        double[] turret = rotate(TURRET_X, TURRET_Y, robotHeading);
        return new double[]{
                cameraX - lens[0] - turret[0],
                cameraY - lens[1] - turret[1],
                robotHeading
        };
    }

    // =====================================================================
    // Pinpoint + corrections
    // =====================================================================

    /** Robot center pose from the Pinpoint: {x mm, y mm, heading rad}. */
    private double[] getPinpoint() {
        pinpoint.update();
        return new double[]{
                pinpoint.getPosX(DistanceUnit.MM),
                pinpoint.getPosY(DistanceUnit.MM),
                pinpoint.getHeading(AngleUnit.RADIANS)
        };
    }

    /**
     * Averages (camera robot pose - Pinpoint) over POSE_SAMPLES clean frames, then nudges the Pinpoint.
     * Averaging the ERROR (not the pose) keeps it right while the robot drives.
     * Heading is only corrected from frames where 2 tags gave the heading (1 tag borrows the Pinpoint's).
     */
    private double[] correct(double[] pin, double[] robot, boolean headingFromTags) {
        errX.add(robot[0] - pin[0]);
        errY.add(robot[1] - pin[1]);
        if (headingFromTags) errHeading.add(normalize(robot[2] - pin[2]));

        if (errX.isReady() && errY.isReady()) {
            double fixX = errX.average();
            double fixY = errY.average();
            errX.clear();
            errY.clear();
            boolean small = Math.hypot(fixX, fixY) <= MAX_POSITION_FIX;
            if (small || (ALLOW_FIRST_FIX && !positionFixedOnce)) {
                pin[0] += fixX;
                pin[1] += fixY;
                pinpoint.setPosX(pin[0], DistanceUnit.MM);
                pinpoint.setPosY(pin[1], DistanceUnit.MM);
                positionFixedOnce = true;
            }
        }

        if (errHeading.isReady()) {
            double fix = errHeading.average();
            errHeading.clear();
            boolean small = Math.abs(fix) <= Math.toRadians(MAX_HEADING_FIX_DEG);
            if (small || (ALLOW_FIRST_FIX && !headingFixedOnce)) {
                pin[2] = normalize(pin[2] + fix);
                pinpoint.setHeading(pin[2], AngleUnit.RADIANS);
                headingFixedOnce = true;
                // Big first fix without an Auto pose = we started in a made-up frame (e.g. 0,0,0), not drift
                if (!small && !startedFromAuto) frameShift += fix;
            }
        }
        return pin;
    }

    /** True once the camera has corrected both position and heading at least once. */
    public boolean isLocalized() {
        return positionFixedOnce && headingFixedOnce;
    }

    /** Robot heading right now (rad), straight from the Pinpoint. Used at init before update() runs. */
    public double currentHeading() {
        pinpoint.update(GoBildaPinpointDriver.ReadData.ONLY_UPDATE_HEADING);
        return pinpoint.getHeading(AngleUnit.RADIANS);
    }

    /**
     * How much the heading frame jumped since the last call (rad), then resets to 0. Only a big FIRST
     * heading fix counts (we started in a made-up frame). Drivetrain uses it so "forward" doesn't swing.
     */
    public double takeFrameShift() {
        double shift = frameShift;
        frameShift = 0;
        return shift;
    }

    /** Puts the Pinpoint at this pose (mm, rad) and forgets any half-finished camera averages. */
    public void resetPose(double x, double y, double heading) {
        pinpoint.setPosition(new Pose2D(DistanceUnit.MM, x, y, AngleUnit.RADIANS, heading));
        errX.clear();
        errY.clear();
        errHeading.clear();
        positionFixedOnce = false;
        headingFixedOnce = false;
        startedFromAuto = false;
    }

    /** The latest Limelight frame, or null if it's not new, too old, or invalid. */
    private LLResult newFrame() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return null;
        if (result.getStaleness() > MAX_FRAME_AGE_MS) return null;
        if (result.getControlHubTimeStamp() == lastFrameTime) return null;
        lastFrameTime = result.getControlHubTimeStamp();
        return result;
    }

    /** Pod settings + starting pose (from Auto if it just ran, else 0,0,0). */
    private void setUpPinpoint() {
        pinpoint.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(POD_TYPE);
        pinpoint.setEncoderDirections(X_POD_DIRECTION, Y_POD_DIRECTION);

        Pose2D start = new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.RADIANS, 0);
        if (PoseStorage.isRecent()) {
            start = PoseStorage.currentPose;
            startedFromAuto = true;
        }
        pinpoint.setPosition(start);
    }

    // =====================================================================
    // Telemetry
    // =====================================================================

    /** Everything to watch while testing (mm, degrees). Doesn't call telemetry.update(). */
    public void addTelemetry(Telemetry t) {
        t.addData("Pose x / y (mm)", "%.0f / %.0f", output[X], output[Y]);
        t.addData("Heading (deg)", "%.1f", Math.toDegrees(output[HEADING]));
        if (cameraPoseValid) {
            t.addData("Camera says robot x / y (mm)", "%.0f / %.0f", cameraRobotX, cameraRobotY);
            t.addData("Camera says heading (deg)", "%.1f  %s", Math.toDegrees(cameraRobotHeading),
                    tags.headingFromTags ? "(from 2 tags)" : "(1 tag: Pinpoint heading)");
        } else {
            t.addData("Camera says", "-- no tags this frame");
        }
        StringBuilder used = new StringBuilder();
        for (TagPose.Seen s : tags.usedTags()) {
            used.append(String.format("%d(%s %.0fmm) ", s.tag.id, s.spot == s.tag.high ? "H" : "L", s.height));
        }
        t.addData("Tags seen / used", "%d / %s", tags.seenTags().size(), used.length() == 0 ? "-" : used.toString());
        t.addData("Localized", "%s  (pos %s, heading %s)%s", isLocalized(),
                positionFixedOnce ? "fixed" : "waiting", headingFixedOnce ? "fixed" : "waiting",
                startedFromAuto ? "  [pose from Auto]" : "");
//        t.addData("Samples", "x/y %d/%d  heading %d/%d%s",
//                Math.min(errX.count(), errY.count()), POSE_SAMPLES, errHeading.count(), POSE_SAMPLES,
//                turretSettled ? "" : "  [turret moving, paused]");
        t.addData("Turret target (deg)", "%.1f", Math.toDegrees(output[TURRET_ANGLE]));
        t.addData("Distance turret -> aim (mm)", "%.0f", output[DISTANCE]);
        t.addData("LL lens -> target tags (mm)", output[LL_DISTANCE] < 0 ? "-- not in view" : String.format("%.0f", output[LL_DISTANCE]));
    }

    // Helpers
    /** Rotates the vector (x, y) by angle (rad). */
    public static double[] rotate(double x, double y, double angle) {
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        return new double[]{x * cos - y * sin, x * sin + y * cos};
    }

    /** Wraps an angle into [-PI, PI]. */
    public static double normalize(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }
}
