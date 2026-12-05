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
import org.firstinspires.ftc.teamcode.Helper.Turret;

// Localization + turret aiming for Argon (biobuzz).
//
//   1. CAMERA on the field    TagPose: 2 closest AprilTags (camera-space pose + target area)
//   2. camera -> TURRET -> ROBOT -> WORLD   cameraToRobot(): take out the lens offset (turns with the turret)
//                                          and the turret offset (fixed to the chassis)
//   3. ROBOT POSITION          Pinpoint runs every loop; the camera's robot pose corrects it (averaged)
//   4. AIM                     vector turret axis -> TARGET gives the turret angle and the distance
//
// Goal choice: HiveVision tip states -> updateTargetFromTips() picks the alliance CELL tipped HIGH.
// Units everywhere: MILLIMETERS and RADIANS (heading 0 = facing +x, counterclockwise is positive).
@Configurable
public class localizer {

    // ---------------- Tunables (live in Panels: localizer) ----------------
    // Alliance + which of its 2 CELLs to aim at. Picked on gamepad1 during INIT (see Main.init_loop),
    // then chooseTarget() sets TARGET. Localization itself uses every HIVE tag either way.
    public static boolean RED_ALLIANCE = true;
    // true = the alliance's SCORE cell (red -> RED_SCORE, blue -> BLUE_SCORE). false = its AUDIENCE cell.
    // Not on the gamepad: auto cell choice (HiveVision) can set this later.
    public static boolean AIM_AT_SCORE = true;

    // Pinpoint pod setup (copied from pedro/Constants.java localizerConfig, inches)
    public static double X_POD_OFFSET_IN = 4.025702288770301;
    public static double Y_POD_OFFSET_IN = -2.234779868538924;
    public static GoBildaPinpointDriver.GoBildaOdometryPods POD_TYPE = GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD;
    public static GoBildaPinpointDriver.EncoderDirection X_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    public static GoBildaPinpointDriver.EncoderDirection Y_POD_DIRECTION = GoBildaPinpointDriver.EncoderDirection.REVERSED; // checked on the field

    // Camera corrections to the Pinpoint
    public static int POSE_SAMPLES = 50;                  // clean frames averaged before correcting the Pinpoint
    public static double POSITION_MIN_SPREAD = 30;        // mm, outlier window floor (see RobustAverager)
    public static double MAX_POSITION_FIX = 75;           // mm, bigger corrections are ignored (was 200)
    // mm, the 50 frames must AGREE this well (std dev of x and of y, after outliers) or the batch is thrown out.
    // Applies to EVERY fix, the first one too: a jumpy batch means the average itself can't be trusted.
    public static double MAX_FIX_SPREAD = 25;
    public static boolean ALLOW_FIRST_FIX = true;         // the very first correction skips MAX_POSITION_FIX only
    public static double MAX_FRAME_AGE_MS = 100;          // ignore Limelight frames older than this
    // Left LED is GREEN (Pinpoint + Limelight) only if a camera fix was applied within this many seconds,
    // otherwise BLUE (Pinpoint only). One fix = POSE_SAMPLES clean frames, about 1.5 s with tags in view.
    public static double LIMELIGHT_FRESH_S = 3;
    // HEADING comes ONLY from the Pinpoint (the camera never changes it), so it must be right from the start.
    // TeleOp without Auto: point the robot this way at init (deg, 0 = facing +x, 180 = facing -x, CCW +).
    public static double START_HEADING_DEG = 0;

    // Where the turret's spin axis is, from the robot center (mm, +x = robot forward, +y = robot left)
    public static double TURRET_X = -63.43;
    public static double TURRET_Y = 0;

    // Where the Limelight lens is, from the turret axis, when the turret faces robot forward (mm)
    public static double CAMERA_X = 132;
    public static double CAMERA_Y = 0;
    // Lens height and pitch live in TagPose (CAMERA_HEIGHT_MM, CAMERA_PITCH_DEG)
    // The 4 CELLs. x, y = AIM POINT (mm), from our CAD table.
    //                                                  x         y      tag IDs
    public static Goal BLUE_SCORE    = new Goal(-492.05,  324.05, 42, 43, 44, 45);
    public static Goal BLUE_AUDIENCE = new Goal( 490.30,  324.05, 38, 39, 40, 41);
    public static Goal RED_SCORE     = new Goal( 490.68, -315.80, 30, 31, 32, 33);
    public static Goal RED_AUDIENCE  = new Goal(-489.79, -323.67, 34, 35, 36, 37);

    // What we aim at. Fixed for now (goal choice is disconnected).
    public static Goal TARGET = RED_SCORE;

    /** Sets TARGET from RED_ALLIANCE + AIM_AT_SCORE. */
    public static void chooseTarget() {
        if (RED_ALLIANCE) TARGET = AIM_AT_SCORE ? RED_SCORE : RED_AUDIENCE;
        else              TARGET = AIM_AT_SCORE ? BLUE_SCORE : BLUE_AUDIENCE;
    }

    /** A cell counts as tipped HIGH when at least 2 of its 4 tags read HIGH. */
    boolean cellIsHigh(Goal cell) {
        int high = 0;
        for (int id : cell.tagIds) {
            if (vision.stateOf(id) == HiveVision.State.HIGH) high++;
        }
        return high >= 2;
    }

    /**
     * Our alliance's cell that is tipped HIGH becomes TARGET. If neither is HIGH right now, TARGET is
     * left alone, so a passing TIPPING reading doesn't flip the aim back and forth.
     */
    void updateTargetFromTips() {
        Goal score = RED_ALLIANCE ? RED_SCORE : BLUE_SCORE;
        Goal audience = RED_ALLIANCE ? RED_AUDIENCE : BLUE_AUDIENCE;
        if (cellIsHigh(score)) TARGET = score;
        else if (cellIsHigh(audience)) TARGET = audience;
    }

    /** e.g. "HIGH 3/4 (1405mm)": the cell's state, how many tags agree, and their average height. */
    String cellSummary(Goal cell) {
        int high = 0, low = 0, known = 0;
        double heightSum = 0;
        for (int id : cell.tagIds) {
            HiveVision.State st = vision.stateOf(id);
            if (st == HiveVision.State.UNKNOWN) continue;
            known++;
            heightSum += vision.averageHeightOf(id);
            if (st == HiveVision.State.HIGH) high++;
            if (st == HiveVision.State.LOW) low++;
        }
        if (known == 0) return "UNKNOWN";
        String state = high >= 2 ? "HIGH" : low >= 2 ? "LOW" : "TIPPING";
        return String.format("%s %d/%d (%.0fmm)", state, Math.max(high, low), known, heightSum / known);
    }

    /** "RED AUDIENCE", "BLUE SCORE", ... for telemetry. */
    public static String targetName() {
        String cell = (TARGET == RED_SCORE || TARGET == BLUE_SCORE) ? "SCORE" : "AUDIENCE";
        return (RED_ALLIANCE ? "RED " : "BLUE ") + cell
                + " (tags " + TARGET.tagIds[0] + "-" + TARGET.tagIds[TARGET.tagIds.length - 1] + ")";
    }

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
    // TURRET_ANGLE: robot-relative (rad), turret axis -> TARGET aim point
    // DISTANCE:     ROBOT CENTER (x, y) -> TARGET aim point, on the floor (mm). The shooter uses this.
    public static final int X = 0, Y = 1, HEADING = 2, TURRET_ANGLE = 3, DISTANCE = 4;
    public double[] output = new double[5];

    // ---------------- Hardware ----------------
    GoBildaPinpointDriver pinpoint;
    Limelight3A limelight;
    public TagPose tags = new TagPose();
    // Per-tag HIGH / LOW / TIPPING state, used to pick which alliance cell is the target
    public HiveVision vision = new HiveVision();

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
    boolean positionFixedOnce = false;
    // Last finished 50-frame average of (camera - Pinpoint), and whether it moved the Pinpoint
    boolean lastBatchValid = false, lastBatchApplied = false;
    double lastBatchErrX = 0, lastBatchErrY = 0, lastBatchSpread = 0;
    String lastBatchWhy = "";
    double frameShift = 0; // see takeFrameShift(); stays 0 now that the camera never changes heading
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
        vision.update(frame);      // tip states (null frame just clears this loop's tags)
        updateTargetFromTips();   // the alliance cell tipped HIGH is the one we aim at
        cameraPoseValid = false;
        if (frame != null && tags.solve(pose[2] + turretAngle)) {
            // 2. camera -> turret -> robot -> world
            double[] robot = cameraToRobot(tags.cameraX, tags.cameraY, tags.cameraHeading);
            cameraRobotX = robot[0];
            cameraRobotY = robot[1];
            cameraRobotHeading = robot[2];
            cameraPoseValid = true;

            // 3. Correct the Pinpoint with it
            if (turretSettled && applyLimelightFixes) pose = correct(pose, robot);
        }
        output[X] = pose[0];
        output[Y] = pose[1];
        output[HEADING] = pose[2];

        // 4. Aim: vector from the TURRET AXIS (it spins there) to the target's aim point
        double[] turretOffset = rotate(TURRET_X, TURRET_Y, output[HEADING]);
        double aimDx = TARGET.x - (output[X] + turretOffset[0]);
        double aimDy = TARGET.y - (output[Y] + turretOffset[1]);
        output[TURRET_ANGLE] = normalize(Math.atan2(aimDy, aimDx) - output[HEADING]);

        // 5. Shooter distance: robot pose (x, y) -> target's aim point
        output[DISTANCE] = Math.hypot(TARGET.x - output[X], TARGET.y - output[Y]);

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
     * Position only: heading is the Pinpoint's and is never changed here.
     */
    private double[] correct(double[] pin, double[] robot) {
        errX.add(robot[0] - pin[0]);
        errY.add(robot[1] - pin[1]);

        if (errX.isReady() && errY.isReady()) {
            double fixX = errX.average();
            double fixY = errY.average();
            lastBatchSpread = Math.max(errX.spread(), errY.spread());
            errX.clear();
            errY.clear();
            boolean small = Math.hypot(fixX, fixY) <= MAX_POSITION_FIX;
            boolean steady = lastBatchSpread <= MAX_FIX_SPREAD;
            lastBatchValid = true;
            lastBatchApplied = steady && (small || (ALLOW_FIRST_FIX && !positionFixedOnce));
            lastBatchWhy = lastBatchApplied ? "applied"
                    : !steady ? String.format("REJECTED: jumpy, spread %.0f > %.0f", lastBatchSpread, MAX_FIX_SPREAD)
                    : String.format("REJECTED: fix %.0f > %.0f", Math.hypot(fixX, fixY), MAX_POSITION_FIX);
            // Once applied, the Pinpoint IS the average, so the remaining error is 0
            lastBatchErrX = lastBatchApplied ? 0 : fixX;
            lastBatchErrY = lastBatchApplied ? 0 : fixY;
            if (lastBatchApplied) {
                pin[0] += fixX;
                pin[1] += fixY;
                pinpoint.setPosX(pin[0], DistanceUnit.MM);
                pinpoint.setPosY(pin[1], DistanceUnit.MM);
                positionFixedOnce = true;
                lastFixNs = System.nanoTime();
            }
        }
        return pin;
    }

    private long lastFixNs = 0; // when the camera last moved the Pinpoint (0 = never)

    /**
     * For the left LED. ODOMETRY_AND_LIMELIGHT = the camera fixed the Pinpoint within LIMELIGHT_FRESH_S,
     * ODOMETRY_ONLY = Pinpoint is READY but no recent camera fix, NONE = Pinpoint isn't working.
     */
    public Turret.Localization localizationState() {
        if (pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) return Turret.Localization.NONE;
        boolean recentFix = lastFixNs != 0 && (System.nanoTime() - lastFixNs) / 1e9 <= LIMELIGHT_FRESH_S;
        return recentFix ? Turret.Localization.ODOMETRY_AND_LIMELIGHT : Turret.Localization.ODOMETRY_ONLY;
    }

    /** True once the camera has corrected the position at least once (heading is always the Pinpoint's). */
    public boolean isLocalized() {
        return positionFixedOnce;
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
        clearCameraAverages();
        positionFixedOnce = false;
        lastFixNs = 0;
        startedFromAuto = false;
    }

    /**
     * Start button: zero the Pinpoint and recalibrate its IMU, then put it at (0, 0, START_HEADING_DEG).
     * ROBOT MUST BE STILL. Blocks the loop for about half a second (the IMU calibration).
     * Wherever the robot is now becomes the HIVE center until the camera fixes the position again.
     */
    public void resetPinpointAndImu() {
        resetAndSet(new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, START_HEADING_DEG));
        clearCameraAverages();
        positionFixedOnce = false;
        lastFixNs = 0;
        startedFromAuto = false;
        PoseStorage.currentPose = null; // don't let an old Auto pose come back on the next init
    }

    private void clearCameraAverages() {
        errX.clear();
        errY.clear();
        lastBatchValid = false;
        lastBatchApplied = false;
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

        Pose2D start = new Pose2D(DistanceUnit.MM, 0, 0, AngleUnit.DEGREES, START_HEADING_DEG);
        if (PoseStorage.isRecent()) {
            start = PoseStorage.currentPose;
            startedFromAuto = true;
        }
        resetAndSet(start);
    }

    /**
     * The Pinpoint keeps its pose between OpModes while powered, and can ignore a setPosition sent right
     * after a reset. So: zero it + recalibrate the IMU (robot must be STILL), wait for that, then set the
     * pose and check it took.
     */
    private void resetAndSet(Pose2D start) {
        pinpoint.resetPosAndIMU();
        sleepMs(400);
        for (int tries = 0; tries < 5; tries++) {
            pinpoint.setPosition(start);
            sleepMs(50);
            pinpoint.update();
            double headingError = normalize(pinpoint.getHeading(AngleUnit.RADIANS) - start.getHeading(AngleUnit.RADIANS));
            if (Math.abs(pinpoint.getPosX(DistanceUnit.MM) - start.getX(DistanceUnit.MM)) < 5
                    && Math.abs(headingError) < Math.toRadians(1)) break;
        }
    }

    private static void sleepMs(long ms) {
        try { Thread.sleep(ms); } catch (InterruptedException e) { Thread.currentThread().interrupt(); }
    }

    // =====================================================================
    // Telemetry
    // =====================================================================

    /**
     * One line per used tag: what the camera MEASURED (forward / left / height from the lens) next to what
     * it SHOULD measure if the Pinpoint pose is right ("pin"). Park the robot where the Pinpoint is correct:
     *   meas ~ pin                    -> camera math is good
     *   both too big by the same %    -> Limelight tag size setting is wrong (distances scale)
     *   left has the wrong sign       -> SIDE_SIGN
     *   height too high/low, forward ok -> CAMERA_PITCH_DEG / CAMERA_HEIGHT_MM
     */
    private void addTagDiagnostics(Telemetry t) {
        if (!cameraPoseValid) return;
        double robotHeading = output[HEADING];
        double camHeading = robotHeading + turretAngle;
        double[] turretOff = rotate(TURRET_X, TURRET_Y, robotHeading);
        double[] lensOff = rotate(CAMERA_X, CAMERA_Y, camHeading);
        double lensX = output[X] + turretOff[0] + lensOff[0];
        double lensY = output[Y] + turretOff[1] + lensOff[1];
        for (TagPose.Seen s : tags.usedTags()) {
            // Expected lens -> tag, turned into the camera's forward/left
            double[] exp = rotate(s.spot.x - lensX, s.spot.y - lensY, -camHeading);
            t.addData("Tag " + s.tag.id, "fwd %.0f (pin %.0f)  left %.0f (pin %.0f)  h %.0f (cad %.0f)",
                    s.forward, exp[0], s.left, exp[1], s.height, s.spot.z);
        }
    }

    /** Everything to watch while testing (mm, degrees). Doesn't call telemetry.update(). */
    public void addTelemetry(Telemetry t) {
        t.addData("Target", targetName());
        Goal score = RED_ALLIANCE ? RED_SCORE : BLUE_SCORE;
        Goal audience = RED_ALLIANCE ? RED_AUDIENCE : BLUE_AUDIENCE;
        t.addData("Cells", "SCORE %s   AUDIENCE %s", cellSummary(score), cellSummary(audience));
        t.addData("Pinpoint status", pinpoint.getDeviceStatus());
        t.addData("Pose x / y (mm)", "%.0f / %.0f", output[X], output[Y]);
        t.addData("Heading (deg)", "%.1f", Math.toDegrees(output[HEADING]));
        // Camera AVERAGE, not one frame: Pinpoint pose + the outlier-filtered (camera - Pinpoint) error.
        // Adding the error back onto the live Pinpoint keeps it right while the robot drives.
        int n = Math.min(errX.count(), errY.count());
        if (n > 0) {
            // Batch filling: running median of this batch's errors (a few bad frames can't move it)
            t.addData("Camera avg robot x / y (mm)", "%.0f / %.0f   (%d/%d frames, spread %.0f)",
                    output[X] + errX.median(), output[Y] + errY.median(), n, POSE_SAMPLES,
                    Math.max(errX.spread(), errY.spread()));
        } else if (lastBatchValid) {
            // Between batches: the last full 50-frame average
            t.addData("Camera avg robot x / y (mm)", "%.0f / %.0f   (last %d, %s)",
                    output[X] + lastBatchErrX, output[Y] + lastBatchErrY, POSE_SAMPLES, lastBatchWhy);
        } else {
            t.addData("Camera avg robot x / y", "-- no samples yet%s",
                    turretSettled ? "" : "  (turret moving, paused)");
        }
        t.addData("Camera sees tags", cameraPoseValid ? String.valueOf(tags.usedTags().size()) : "none this frame");
        StringBuilder used = new StringBuilder();
        for (TagPose.Seen s : tags.usedTags()) {
            used.append(String.format("%d(%s %.0fmm) ", s.tag.id, s.spot == s.tag.high ? "H" : "L", s.height));
        }
        t.addData("Tags seen / used", "%d / %s", tags.seenTags().size(), used.length() == 0 ? "-" : used.toString());
        StringBuilder ignored = new StringBuilder();
        for (TagPose.Seen s : tags.seenTags()) if (!tags.usedTags().contains(s)) ignored.append(s.tag.id).append(' ');
        if (ignored.length() > 0) t.addData("Tags ignored", ignored.toString());
        addTagDiagnostics(t);
        t.addData("Localized", "%s  (heading: Pinpoint only)%s", isLocalized(),
                startedFromAuto ? "  [pose from Auto]" : "");
//        t.addData("Samples", "x/y %d/%d  heading %d/%d%s",
//                Math.min(errX.count(), errY.count()), POSE_SAMPLES,
//                turretSettled ? "" : "  [turret moving, paused]");
        t.addData("Turret target (deg)", "%.1f", Math.toDegrees(output[TURRET_ANGLE]));
        t.addData("Distance robot -> target (mm)", "%.0f", output[DISTANCE]);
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
