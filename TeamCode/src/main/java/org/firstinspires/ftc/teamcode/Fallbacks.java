package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Helper.GamepadHelper;
import org.firstinspires.ftc.teamcode.Helper.Turret;

/**
 * GAMEPAD 2 FALLBACKS, for when something breaks mid-match.
 * NOTHING here happens unless BOTH gamepad2 triggers are held down (hold them FIRST, then press the button),
 * so a stray press can never fire one.
 *
 *   Hold both triggers +
 *     right stick left/right     1. TURRET BY HAND. The turret stops auto-aiming and turns with the stick.
 *                                   It stays where you leave it after you let go of the triggers.
 *     B                             turret back to AUTO-AIM.
 *     hold LEFT or RIGHT bumper,    2. CORNER LOCALIZATION. The robot is in our alliance's left / right corner
 *     then press X                     (left / right as our drivers see it), BACK flat on our alliance wall,
 *                                      SIDE flat on the side wall, facing away from the drivers. Resets the
 *                                      position AND the heading to that corner. Uses the alliance picked at INIT.
 *     Y                          3. FIXED SHOT on/off. Shot table off: flywheel 1000 ticks/s, hood 1750 us
 *                                   (Shooter.FALLBACK_VEL / FALLBACK_HOOD_US). Press again to go back to the table.
 */
public class Fallbacks {

    // Both gamepad2 triggers past this (0 = up, 1 = fully pressed) = fallbacks armed
    private static final double TRIGGER_DOWN = 0.5;

    // 1. Turret by hand: full stick turns it this fast (deg/s). Inside the deadzone the stick does nothing.
    private static final double MANUAL_TURRET_DEG_PER_S = 180;
    private static final double STICK_DEADZONE = 0.1;

    // 2. Corners. Field is 144 in square: walls at +-1828.8 mm from the HIVE center (our 0, 0).
    // Robot is 18 in LONG (front to back) and 16 in WIDE (side to side). In the corner its BACK is on the
    // alliance wall, so its center is 9 in (228.6 mm) off that wall, and its SIDE is on the side wall,
    // so its center is 8 in (203.2 mm) off that one.
    private static final double WALL_MM = 1828.8;
    private static final double HALF_LENGTH_MM = 228.6;
    private static final double HALF_WIDTH_MM = 203.2;

    private final Gamepad pad;
    private final GamepadHelper edges;

    /** True while the turret follows the gamepad2 stick instead of auto-aiming. */
    public boolean manualTurret = false;
    /** Where the stick has put the turret (rad, robot-relative, + = left). */
    public double manualTurretAngle = 0;

    private long lastNs = 0;
    private String lastCorner = "none";

    /** @param gamepad2Edges the gamepad2 GamepadHelper (Main updates it every loop) */
    public Fallbacks(OpMode op, GamepadHelper gamepad2Edges) {
        pad = op.gamepad2;
        edges = gamepad2Edges;
    }

    /** True while BOTH gamepad2 triggers are held. */
    public boolean armed() {
        return pad.left_trigger > TRIGGER_DOWN && pad.right_trigger > TRIGGER_DOWN;
    }

    /** Call once per loop, after the gamepad2 GamepadHelper's update(). */
    public void update(localizer localize, Turret turret, Shooter shoot, Drivetrain dt) {
        long now = System.nanoTime();
        double dtS = (lastNs == 0) ? 0 : Math.min(0.1, (now - lastNs) / 1e9);
        lastNs = now;
        if (!armed()) return;

        // 1. Turret by hand: stick right = turret turns right (clockwise = smaller angle)
        double stick = Math.abs(pad.right_stick_x) > STICK_DEADZONE ? pad.right_stick_x : 0;
        if (stick != 0) {
            if (!manualTurret) {
                manualTurret = true;
                manualTurretAngle = turret.getCommandedAngle(); // start from where it is, no jump
            }
            manualTurretAngle -= stick * Math.toRadians(MANUAL_TURRET_DEG_PER_S) * dtS;
            double min = Math.toRadians(Turret.MIN_ANGLE_DEG), max = Math.toRadians(Turret.MAX_ANGLE_DEG);
            manualTurretAngle = Math.max(min, Math.min(max, manualTurretAngle));
        }
        if (edges.edge.get("b") == 1) manualTurret = false; // back to auto-aim

        // 2. Corner localization: exactly one bumper held says which corner
        if (edges.edge.get("x") == 1 && pad.left_bumper != pad.right_bumper) {
            boolean left = pad.left_bumper;
            Pose corner = cornerPose(localizer.RED_ALLIANCE, left);
            localize.setKnownPose(corner.x, corner.y, corner.heading);
            dt.resetHeadingHold(); // the heading just jumped: don't let the heading hold spin to "fix" it
            lastCorner = (localizer.RED_ALLIANCE ? "RED " : "BLUE ") + (left ? "LEFT" : "RIGHT");
        }

        // 3. Fixed shot on/off
        if (edges.edge.get("y") == 1) shoot.fixedShotFallback = !shoot.fixedShotFallback;
    }

    /** A pose on our field (mm, mm, rad). */
    public static class Pose {
        public final double x, y, heading;
        Pose(double x, double y, double heading) { this.x = x; this.y = y; this.heading = heading; }
    }

    /**
     * Where the robot center is in an alliance corner, back on the alliance wall, facing away from the drivers.
     * Red (drivers on the -y wall, facing +y): left = (-1626, -1600), right = (1626, -1600), heading 90.
     * Blue (drivers on the +y wall, facing -y): left = (1626, 1600), right = (-1626, 1600), heading -90.
     * (1600 = 72 in - 9 in, half the LENGTH, off the alliance wall. 1626 = 72 in - 8 in, half the WIDTH,
     * off the side wall.)
     */
    public static Pose cornerPose(boolean red, boolean left) {
        double forward = Math.toRadians(red ? Drivetrain.RED_FORWARD_DEG : Drivetrain.BLUE_FORWARD_DEG);
        double fx = Math.cos(forward), fy = Math.sin(forward); // away from our drivers
        double lx = -fy, ly = fx;                              // our drivers' left
        double side = left ? 1 : -1;
        double back = WALL_MM - HALF_LENGTH_MM;                // center from the field center, toward our wall
        double sideways = WALL_MM - HALF_WIDTH_MM;             // center from the field center, toward the side wall
        return new Pose(-fx * back + side * lx * sideways, -fy * back + side * ly * sideways, forward);
    }

    /** One line for telemetry. */
    public String status(Shooter shoot) {
        return String.format("%s | turret %s | shot %s | last corner %s",
                armed() ? "ARMED" : "off (hold both triggers)",
                manualTurret ? String.format("BY HAND %.0f deg", Math.toDegrees(manualTurretAngle)) : "auto-aim",
                shoot.fixedShotFallback ? String.format("FIXED %.0f / %.0f", Shooter.FALLBACK_VEL, Shooter.FALLBACK_HOOD_US)
                        : "table",
                lastCorner);
    }
}
