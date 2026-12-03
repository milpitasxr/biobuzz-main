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
    public static double DROP_BOOST = 2;      // extra voltage added during a shot
    public boolean runFlywheel = false;
    public double batteryVoltage = 0;

    private double filteredVelocity = 0;

    // Panels telemetry: numbers sent here can be graphed in the Panels Graph tab
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    // Hood servo PWM range in microseconds; position 0..1 maps onto this range
    public static final double HOOD_MIN_US = 1371;
    public static final double HOOD_MAX_US = 2239;

    // ONE constant shot for every position (Auto launch spots are all the same distance from their cell).
    // Hood command in microseconds, between HOOD_MIN_US (1371) and HOOD_MAX_US (2239)
    public static double hoodAng = 2239;
    // Flywheel target speed, ticks/sec
    public static double Vel = 950;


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
            double boost = error > DROP_THRESHOLD ? DROP_BOOST / batteryVoltage : 0;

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

    public double getHoodAngle(double x) {
//        x = Math.min(4000, x);
//        // Coefficients extracted from the image
//        double c4 = -4.99365E-14;  // x^4 coefficient
//        double c3 =  5.66022E-10;  // x^3 coefficient
//        double c2 = -0.00000233697;// x^2 coefficient
//        double c1 =  0.00415686;   // x^1 coefficient
//        double c0 = -1.68632;      // Constant (Intercept)
//
//        // Calculate the polynomial
//        // y = c4*x^4 + c3*x^3 + c2*x^2 + c1*x + c0
//        double y = (c4 * Math.pow(x, 4))
//                + (c3 * Math.pow(x, 3))
//                + (c2 * Math.pow(x, 2))
//                + (c1 * x)
//                + c0;
//
//        y = Math.min(1, Math.max(0, y));
//        op.telemetry.addData("hood", y);
//        return y;
        return hoodAng;
    }

    public double getVelocity(double x) {
//        op.telemetry.addData("x", x);
//
//        x = Math.min(4000, x);
//        // Coefficients extracted from the image
//        // Note: 'E' notation represents "times 10 to the power of"
//        // --- OPTION 2: Coefficients from the graph screenshot (fbd08a) ---
//        // Uncomment this block to use the other equation found in the UI
//        double c4 = -3.24278E-11;
//        double c3 =  3.7221E-7;
//        double c2 = -0.00148636;
//        double c1 =  2.56056;
//        double c0 = -234.14161;
//
//        // Calculate the polynomial
//        // y = c4*x^4 + c3*x^3 + c2*x^2 + c1*x + c0
//        double y = (c4 * Math.pow(x, 4))
//                + (c3 * Math.pow(x, 3))
//                + (c2 * Math.pow(x, 2))
//                + (c1 * x)
//                + c0;
//
//        op.telemetry.addData("y", y);
//
//        y = Math.max(900, Math.min(1700,y));
//        op.telemetry.addData("velocity", y);
//        return y;
        return Vel;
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

        if(runFlywheel){
            // using distance to adjust setpoint
            //so regression is like f(turret.distWorld) whatever that f is linear quartic cubic
            setFlywheelSpeed(getVelocity(dist));

        } else {
            // ion know why we got updateflywheel it can lwk js be here
            setFlywheelSpeed(0);  // stops the motors and clears the integral
        }

        // ---- Graphable values (open the Graph tab in Panels) ----
        // Plain numbers so Panels can plot them; target reads 0 while the flywheel is off.
        double target = runFlywheel ? getVelocity(dist) : 0;
        panels.addData("Target velocity", target);
        panels.addData("Current velocity", filteredVelocity);
        panels.addData("Error", target - filteredVelocity);
        panels.update();  // sends to Panels only; Main still calls telemetry.update() for the Driver Hub

        op.telemetry.addData("target / current / error", "%.0f / %.0f / %.0f",
                target, filteredVelocity, target - filteredVelocity);
    }
}