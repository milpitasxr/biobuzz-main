package org.firstinspires.ftc.teamcode.Helper;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/**
 * Turret hardware: two Axon MAX MK2 servos in servo mode (config names "leftTurret" and "rightTurret"),
 * geared 1:1 to the turret, and two goBILDA RGB indicator lights ("leftLED" and "rightLED").
 *
 * Angles are RADIANS relative to robot forward, counterclockwise positive (same as the localizer):
 *   0 = facing robot forward, +PI/2 = facing robot left.
 *
 * The servos don't report where they are, so the turret's CURRENT angle is an estimate: it moves toward
 * the commanded angle at MAX_SPEED_DEG_PER_S. The localizer needs that angle, because the Limelight
 * rides on the turret.
 */
@Configurable
public class Turret {

    // Full servo travel: 505 us = turret all the way LEFT, 2495 us = all the way RIGHT.
    private static final int PWM_MIN_US = 505;
    private static final int PWM_MAX_US = 2495;

    // ---------------- Tunables (measure these, see the TurretTest steps) ----------------
    // Servo position (0-1) where the turret faces robot forward.
    public static double CENTER_POSITION = 0.5;
    // The Axon MAX MK2 turns SERVO_TRAVEL_DEG over 505-2495 us (one "rotation"),
    // and one servo rotation turns the turret GEAR_RATIO of that.
    public static double SERVO_TRAVEL_DEG = 350;
    public static double GEAR_RATIO = 0.85;
    // +1 if a BIGGER servo position turns the turret LEFT (counterclockwise from above), -1 if right.
    // Set on the robot: the turret turned the opposite way of the aim angle with -1, so +1.
    public static double DIRECTION = 1;
    // Furthest the turret may turn each way from forward, degrees. Full travel is 350 * 0.85 = 297.5,
    // so +-148.75 from center; keep a little margin so we never slam the end of the servo's range.
    // +1 = use the localizer's aim angle as given. Leave at +1: fix a wrong-way turret with DIRECTION.
    public static double AIM_SIGN = 1;
    public static double MIN_ANGLE_DEG = -145;
    public static double MAX_ANGLE_DEG = 145;

    /** Turret degrees from servo position 0 to position 1 (297.5 with the values above). */
    public static double turretRangeDeg() { return SERVO_TRAVEL_DEG * GEAR_RATIO; }

    // How fast the turret really turns under load (deg/s). Lower = more careful estimate.
    public static double MAX_SPEED_DEG_PER_S = 400;
    // Estimate within this of the target counts as "settled" (deg)
    public static double SETTLED_DEG = 1;

    // goBILDA RGB indicator light: PWM 500-2500 us, and the color follows the pulse width.
    // Servo positions from goBILDA's color chart (product page). Tune live in Panels if a color looks off.
    public static double LED_OFF    = 0.0;    // dark
    public static double LED_RED    = 0.277;
    public static double LED_GREEN  = 0.500;
    public static double LED_CYAN   = 0.555;  // goBILDA calls it "Azure"
    public static double LED_BLUE   = 0.611;
    public static double LED_PURPLE = 0.722;  // goBILDA calls it "Violet"

    /** Left light: how the robot knows where it is. */
    public enum Localization { NONE, ODOMETRY_ONLY, ODOMETRY_AND_LIMELIGHT }

    private final ServoImplEx servoA;
    private final ServoImplEx servoB;
    private final ServoImplEx led1;
    private final ServoImplEx led2;

    private double aimTarget = 0;      // rad, where the localizer wants the turret (may be far away)
    private double commandedAngle = 0; // rad, where we are currently telling the servos to go (slews toward aimTarget)
    private double estimatedAngle = 0; // rad, where we think the turret is right now
    private long lastUpdateNs = 0;

    public Turret(OpMode op) {
        servoA = op.hardwareMap.get(ServoImplEx.class, "leftTurret");
        servoB = op.hardwareMap.get(ServoImplEx.class, "rightTurret");

        PwmControl.PwmRange range = new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US);
        servoA.setPwmRange(range);
        servoB.setPwmRange(range);

        servoA.setDirection(Servo.Direction.FORWARD);
        servoB.setDirection(Servo.Direction.FORWARD);

        servoA.setPwmEnable();
        servoB.setPwmEnable();

        // The RGB lights are PWM devices, so they're set up like servos with the 500-2500 us range.
        led1 = op.hardwareMap.get(ServoImplEx.class, "leftLED");
        led2 = op.hardwareMap.get(ServoImplEx.class, "rightLED");
        PwmControl.PwmRange ledRange = new PwmControl.PwmRange(500, 2500);
        led1.setPwmRange(ledRange);
        led2.setPwmRange(ledRange);
        led1.setPwmEnable();
        led2.setPwmEnable();
    }

    // ---------------- Angle control (what the robot code uses) ----------------

    /**
     * Point the turret at this angle (rad, robot-relative, from localizer output[TURRET_ANGLE]).
     * Angles it can't reach are handled by reachableAngle().
     */
    public void aimAt(double targetAngle) {
        // AIM_SIGN = -1 would negate the target the localizer asks for. Should stay +1.
        aimTarget = reachableAngle(AIM_SIGN * targetAngle);
    }

    /**
     * Call ONCE per loop, BEFORE the localizer. Slews the commanded angle toward the aim target at
     * MAX_SPEED_DEG_PER_S, sends that to the servos, and moves the angle estimate after it.
     */
    public void update() {
        long now = System.nanoTime();
        double dt = (lastUpdateNs == 0) ? 0 : (now - lastUpdateNs) / 1e9;
        lastUpdateNs = now;
        if (dt > 0.2) dt = 0.2; // a long pause (init, lag spike) shouldn't teleport the estimate

        // Rate-limit the command itself: the servos get the true speed limit, not a jump to the target.
        double cmdStep = Math.toRadians(MAX_SPEED_DEG_PER_S) * dt;
        double toTarget = aimTarget - commandedAngle;
        if (Math.abs(toTarget) <= cmdStep) commandedAngle = aimTarget;
        else commandedAngle += Math.signum(toTarget) * cmdStep;
        setPosition(angleToPosition(commandedAngle));

        double maxStep = Math.toRadians(MAX_SPEED_DEG_PER_S) * dt;
        double left = commandedAngle - estimatedAngle; // NOT wrapped: the turret can't spin through its limits
        if (Math.abs(left) <= maxStep) estimatedAngle = commandedAngle;
        else estimatedAngle += Math.signum(left) * maxStep;
    }

    /** Where the turret is pointing right now (rad, robot-relative), estimated. */
    public double getAngle() { return estimatedAngle; }

    /** Where we told it to go (rad). */
    public double getCommandedAngle() { return commandedAngle; }

    /** True when the turret should have finished moving, so the Limelight's view can be trusted. */
    public boolean isSettled() {
        return Math.abs(commandedAngle - estimatedAngle) <= Math.toRadians(SETTLED_DEG);
    }

    /** Turret angle (rad) -> servo position (0-1). */
    public static double angleToPosition(double angle) {
        double position = CENTER_POSITION + DIRECTION * Math.toDegrees(angle) / turretRangeDeg();
        return Math.max(0, Math.min(1, position));
    }

    /**
     * The goal can be anywhere around the robot (-PI to PI), but the turret can only turn from
     * MIN_ANGLE_DEG to MAX_ANGLE_DEG. Returns the angle we'll actually send the turret to.
     */
    double reachableAngle(double target) {
        // Past a limit: stop at that limit. The estimate (and so the camera math) then matches
        // where the turret really is, instead of a spot it can't get to.
        double min = Math.toRadians(MIN_ANGLE_DEG), max = Math.toRadians(MAX_ANGLE_DEG);
        return Math.max(min, Math.min(max, target));
    }

    // ---------------- Raw access (TurretTest) ----------------

    /** Moves both turret servos to the given position (0.0 to 1.0). Doesn't update the angle estimate. */
    public void setPosition(double position) {
        servoA.setPosition(position);
        servoB.setPosition(position);
    }

    /**
     * LEFT light = localization:  GREEN Pinpoint + Limelight,  BLUE Pinpoint only,  OFF nothing.
     * RIGHT light = game pieces / shooter, first match wins:
     *   PURPLE  shooting right now (balls going through the shooter)
     *   GREEN   4 balls + flywheel on
     *   CYAN    4 balls + flywheel off
     *   RED     not 4 balls
     */
    public void setLeds(Localization localization, boolean fullLoad, boolean flywheelOn, boolean shooting) {
        switch (localization) {
            case ODOMETRY_AND_LIMELIGHT: led1.setPosition(LED_GREEN); break;
            case ODOMETRY_ONLY:          led1.setPosition(LED_BLUE);  break;
            default:                     led1.setPosition(LED_OFF);   break;
        }

        double right;
        if (shooting)                    right = LED_PURPLE;
        else if (fullLoad && flywheelOn) right = LED_GREEN;
        else if (fullLoad)               right = LED_CYAN;
        else                             right = LED_RED;
        led2.setPosition(right);
    }
}
