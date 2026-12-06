package org.firstinspires.ftc.teamcode;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Helper.GamepadHelper;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import org.firstinspires.ftc.teamcode.Helper.PIDController;
import com.qualcomm.robotcore.util.Range;
// @Configurable: every public static (non-final) field below shows up in Panels under "Shooter"
// and can be changed live while the OpMode runs (hoodAng, Vel, PID/FF constants).

@Configurable
public class Shooter {

    OpMode op;
    GamepadHelper xbox;
    ServoImplEx hood;
    DcMotorEx shooter1;
    DcMotorEx shooter2;

    // Telemetry goes to the Driver Hub; Main calls telemetry.update() once per loop.

    // ---------------- Feedforward (from the voltage vs velocity fit) ----------------
    // volts = kS + kV * velocity, then divided by battery voltage to get power
    public static double kS = 1.33;              // volts to overcome friction
    public static double kV = 0.00461;           // volts per (tick/sec)

    // ---------------- PID (error in ticks/sec, output in motor power) ----------------
    // Values from ShooterVelocityTuner
    public static double Kp = 0.002;
    public static double Ki = 0;
    public static double Kd = 0;
    public static double maxI = 0.3;             // cap on the accumulated integral
    PIDController pid = new PIDController(Kp, Ki, Kd, maxI);

    // ---------------- Velocity filter (alpha smoothing) ----------------
    // filtered = alpha * previous + (1 - alpha) * raw. 0 = no filter, closer to 1 = smoother but laggier.
    // Bare motors (28 ticks/rev) read noisy velocity.
    public static double VELOCITY_FILTER = 0.6;

    // anti-RPM-drop parameters
    public static double DROP_THRESHOLD = 50;   // ticks/sec drop that triggers boost
    public static double DROP_BOOST = 2;        // extra voltage added during a shot (TeleOp)
    public static double AUTO_DROP_BOOST = 1.8; // the same, but for the autos (tuned 2026-12-05)
    public boolean inAuto = false;              // the autos set this, so they use AUTO_DROP_BOOST
    public boolean runFlywheel = false;
    public double batteryVoltage = 0;

    // ---------------- Spin-up ramp ----------------
    // Turning on, the target speed climbs at this rate (ticks/sec per second) instead of jumping to Vel.
    // Both flywheel motors slammed to full power at once (e.g. at START, with the turret also moving) can sag
    // the battery enough to reboot the Control Hub. 1500 = 0 -> 975 in about 0.65 s. Higher = faster spin-up.
    public static double SPINUP_RATE = 800;
    // Teleop: flywheel turns itself on at START (dpad right still toggles it). false = starts off.
    public static boolean ON_AT_START = true;
    // Flywheel within this many ticks/sec of the shot table's speed counts as "at speed" (right light)
    public static double AT_SPEED_TOLERANCE = 50;
    /** True when the flywheel is on and at the shot table's speed for the current distance. */
    public boolean atSpeed = false;
    private double rampTarget = 0;   // the target speed being sent right now (ticks/sec)
    private long lastRampNs = 0;

    private double filteredVelocity = 0;

    // Panels telemetry: numbers sent here can be graphed in the Panels Graph tab
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    // Hood servo PWM range in microseconds; position 0..1 maps onto this range
    public static final double HOOD_MIN_US = 1100;
    public static final double HOOD_MAX_US = 2200;

    // FIXED shot, used by Auto (it passes distance 0) and by teleop when USE_SHOT_TABLE is off.
    // Hood command in microseconds, between HOOD_MIN_US and HOOD_MAX_US
    public static double hoodAng = 1750;  // tuned 2026-12-05 from the first launch spot
    // Flywheel target speed, ticks/sec
    public static double Vel = 975;       // tuned 2026-12-05 from the first launch spot

    // ---------------- Distance -> shot table (teleop) ----------------
    // Measured on the field: distance robot -> target (mm, the "Distance robot -> target" telemetry line),
    // and the flywheel speed (ticks/sec) + hood (us) that scored from there. Rows sorted by distance.
    // Between two rows the speed and hood are blended in a straight line. Closer than the first row or
    // farther than the last: that end row's values (no guessing outside what was measured).
    // To add a point: put it in all three lists, in distance order.
    public static boolean USE_SHOT_TABLE = true;  // false = fixed Vel / hoodAng everywhere (Panels)

    // ---------------- Gamepad2 fallback: fixed shot ----------------
    // Fallbacks (gamepad2: both triggers + Y) turns the table off and shoots this everywhere until pressed again.
    public static double FALLBACK_VEL = 1000;
    public static double FALLBACK_HOOD_US = 1750;
    public boolean fixedShotFallback = false;
    private static final double[] TABLE_DIST_MM = {  500,  625,  766, 1032, 1200, 1380};
    private static final double[] TABLE_VEL     = {  900,  950,  965, 1000, 1050, 1050};
    private static final double[] TABLE_HOOD_US = { 1100, 1325, 1425, 1500, 1850, 1900};


    public Shooter(OpMode opMode, GamepadHelper gamepadHelper){
        op = opMode;
        xbox = gamepadHelper;

        hood = op.hardwareMap.get(ServoImplEx.class, "hood");
        hood.setPwmRange(new PwmControl.PwmRange(HOOD_MIN_US, HOOD_MAX_US));

        shooter1 = op.hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter1.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        shooter1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);

        shooter2 = op.hardwareMap.get(DcMotorEx.class, "shooter2");
        shooter2.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
    }

    // Read shooter1 and smooth the result. Called every loop, flywheel on or off,
    // so the filter is already tracking the real speed when the flywheel turns on.
    private double readVelocity(){
        double rawVelocity = shooter1.getVelocity();  // ticks per second
        filteredVelocity = VELOCITY_FILTER * filteredVelocity + (1 - VELOCITY_FILTER) * rawVelocity;
        op.telemetry.addData("Raw velocity", "%.0f", rawVelocity);
        return filteredVelocity;
    }

    /** Smoothed flywheel speed (ticks/sec) from the last updateShooter() call. Auto uses it to wait for spin-up. */
    public double getMeasuredVelocity(){
        return filteredVelocity;
    }

    void setFlywheelSpeed(double tarVel){
        double curVel = filteredVelocity;
        double error = tarVel - curVel;
        double pow;

        if(tarVel <= 0){
            pow = 0;
            pid.reset();  // reset integral when stopping
        } else {
            // Feedforward: predicted voltage for this speed, converted to power
            double feedforward = (kS + kV * tarVel) / batteryVoltage;

            // PID output is in motor power (that's how Kp was tuned), so it is NOT divided by battery voltage
            pid.setConstants(Kp, Ki, Kd, maxI);
            double PID = pid.update(error);

            // Anti-RPM-drop boost for rapid fire (volts -> power)
            double boostVolts = inAuto ? AUTO_DROP_BOOST : DROP_BOOST;
            double boost = error > DROP_THRESHOLD ? boostVolts / batteryVoltage : 0;

            pow = feedforward + PID + boost;
            op.telemetry.addData("boost", boost > 0);
        }

        // A flywheel should never be driven backwards
        pow = Range.clip(pow, 0, 1.0);
        shooter1.setPower(pow);
        shooter2.setPower(pow);

        op.telemetry.addData("power", "%.3f", pow);
    }

    void setFlywheelVoltage(double volt){
        double pow = volt / batteryVoltage;
        if(Math.abs(pow) > 1){
            op.telemetry.addData("DEBUG", "NOT TESTABLE");
        }
        shooter1.setPower(Range.clip(pow, -1.0, 1.0));
        shooter2.setPower(Range.clip(pow, -1.0, 1.0));

        op.telemetry.addData("BatVolts: ", batteryVoltage);
        op.telemetry.addData("Velocity: ", filteredVelocity);
    }

    // Command the hood in microseconds; converts to the 0..1 position the SDK expects
    void setHoodMicroseconds(double us){
        us = Range.clip(us, HOOD_MIN_US, HOOD_MAX_US);
        hood.setPosition((us - HOOD_MIN_US) / (HOOD_MAX_US - HOOD_MIN_US));
        op.telemetry.addData("hood (us)", us);
    }

    /** Hood (us) for this distance (mm): the shot table, or the fixed hoodAng (Auto passes 0). */
    public double getHoodAngle(double dist) {
        if (fixedShotFallback) return FALLBACK_HOOD_US;
        if (!USE_SHOT_TABLE || dist <= 0) return hoodAng;
        return interpolate(TABLE_DIST_MM, TABLE_HOOD_US, dist);
    }

    /** Flywheel speed (ticks/sec) for this distance (mm): the shot table, or the fixed Vel (Auto passes 0). */
    public double getVelocity(double dist) {
        if (fixedShotFallback) return FALLBACK_VEL;
        if (!USE_SHOT_TABLE || dist <= 0) return Vel;
        return interpolate(TABLE_DIST_MM, TABLE_VEL, dist);
    }

    /**
     * Straight-line blend between the two table rows around x (xs sorted, smallest first).
     * Below the first row / above the last: that row's value.
     * Example: x = 700 sits between 625 (950) and 766 (965), 53% of the way -> 950 + 0.53 * 15 = 958.
     */
    static double interpolate(double[] xs, double[] ys, double x) {
        int last = xs.length - 1;
        if (x <= xs[0]) return ys[0];
        if (x >= xs[last]) return ys[last];
        for (int i = 1; i <= last; i++) {
            if (x <= xs[i]) {
                double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
                return ys[i - 1] + t * (ys[i] - ys[i - 1]);
            }
        }
        return ys[last];
    }


    void updateFlywheel(double dist){
        if(runFlywheel){
            // using distance to adjust setpoint and hood angle
            //so regression is like f(turret.distWorld) whatever that f is linear quartic cubic
            setFlywheelSpeed(getVelocity(dist));
            setHoodMicroseconds(getHoodAngle(dist));

        } else {
            setFlywheelVoltage(0);
        }
    }

    /**
     * Moves rampTarget toward goal: up at SPINUP_RATE, down instantly. Turned on while still coasting, it
     * starts from the speed the wheel is already at. Once at speed it IS the goal, so shots aren't slowed.
     */
    private double rampToward(double goal){
        long now = System.nanoTime();
        double dt = (lastRampNs == 0) ? 0 : Math.min(0.1, (now - lastRampNs) / 1e9);
        lastRampNs = now;

        if (goal <= 0) {
            rampTarget = 0;
        } else if (goal <= rampTarget) {
            rampTarget = goal;                                  // slowing down / already there: no ramp
        } else {
            rampTarget = Math.max(rampTarget, Math.min(filteredVelocity, goal)); // pick up a coasting wheel
            rampTarget = Math.min(goal, rampTarget + SPINUP_RATE * dt);
        }
        return rampTarget;
    }

    public void updateShooter(double volts, double dist){
        batteryVoltage = volts > 0 ? volts : 12.0;  // guard against a bad voltage reading
        readVelocity();
        // Toggle flywheel
        if(xbox.edge.get("dpad_right")==1){
            runFlywheel = !runFlywheel;
        }
        // Hood is commanded every loop, flywheel on or off, so Panels edits to hoodAng move it right away
        setHoodMicroseconds(getHoodAngle(dist));
        op.telemetry.addData("Shooter cfg (hoodAng / Vel / Kp)", "%.0f / %.0f / %.4f", hoodAng, Vel, Kp);

        // Ramped target: climbs toward the real one at SPINUP_RATE, so turning on doesn't slam full power
        double target = rampToward(runFlywheel ? getVelocity(dist) : 0);
        if(runFlywheel){
            // using distance to adjust setpoint
            //so regression is like f(turret.distWorld) whatever that f is linear quartic cubic
            setFlywheelSpeed(target);

        } else {
            // ion know why we got updateflywheel it can lwk js be here
            setFlywheelSpeed(0);  // stops the motors and clears the integral
        }

        // At speed = flywheel on AND within AT_SPEED_TOLERANCE of the table's speed for this distance
        // (the real goal, not the ramp). Drives the right light.
        atSpeed = runFlywheel && Math.abs(getVelocity(dist) - filteredVelocity) <= AT_SPEED_TOLERANCE;

        // ---- Graphable values (open the Graph tab in Panels) ----
        // Plain numbers so Panels can plot them; target reads 0 while the flywheel is off.
        panels.addData("Target velocity", target);
        panels.addData("Current velocity", filteredVelocity);
        panels.addData("Error", target - filteredVelocity);
        panels.update();  // sends to Panels only; Main still calls telemetry.update() for the Driver Hub

        op.telemetry.addData("target / current / error", "%.0f / %.0f / %.0f",
                target, filteredVelocity, target - filteredVelocity);
    }
}