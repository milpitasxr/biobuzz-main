package org.firstinspires.ftc.teamcode;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.Helper.PIDController;

// @Configurable: every public static (non-final) field shows up in Panels under "Drivetrain"
@Configurable
public class Drivetrain {
    DcMotorEx leftFront, leftBack, rightFront, rightBack;
    OpMode op;
    public double powerFactor = 1;
    Gamepad xbox;

    // The driver's "forward", stored as a FIELD direction (rad). Since the heading we drive with is the
    // localizer's field heading, every Limelight heading fix makes driving more accurate instead of
    // swinging the controls around.
    double driverForward;

    // Field direction pointing away from each alliance's driver station (deg).
    // TODO: measure: stand where the drivers stand, point the robot away from you, read the field heading.
    public static double RED_FORWARD_DEG = 90;
    public static double BLUE_FORWARD_DEG = -90;

    // Tune these for your bot
    static final double DRIVE_DEADZONE = 0.05;      // ignore tiny stick drift
    static final double TURN_FACTOR = 0.6;   // how fast right stick spins the bot

    // ---------------- Heading hold PID (live from Panels) ----------------
    // When the right stick is let go, the PID holds the robot at targetHeading.
    // Error is in RADIANS, output is turn power (same units as the stick turn).
    public static double Kp = 1.0;
    public static double Ki = 0;
    public static double Kd = 0;
    public static double max_Integral = 0.5;        // cap on the integral sum (rad*s)
    public static double max_power = 0.6;    // most turn power the PID may use
    public static boolean HEADING_HOLD = true;       // false = plain stick turning, no PID
    // After the stick is released, lock the heading once the robot turns slower than this (deg/s)
    public static double LOCK_RATE_DEG_PER_S = 20;

    PIDController headingPID = new PIDController(Kp, Ki, Kd, max_Integral);
    double targetHeading;          // field heading (rad) the PID holds
    boolean holdingHeading = false;
    double lastFieldHeading;       // last loop's heading, for the turn rate
    long lastHeadingNs = 0;
    double lastTurnRate = 0;       // rad/s, kept for telemetry
    long noHoldUntilNs = 0;        // don't lock a heading before this (just after a heading reset)

    /**
     * The heading was just reset by hand (gamepad2 corner fallback): drop the held heading, which is in the
     * old frame, so the robot doesn't spin to "fix" it. Waits 0.25 s for the Pinpoint's new heading to come
     * through, then holds wherever the robot is.
     */
    public void resetHeadingHold() {
        holdingHeading = false;
        headingPID.reset();
        noHoldUntilNs = System.nanoTime() + 250_000_000L;
    }

    /**
     * @param startHeading    the robot's field heading at init (rad), from the localizer
     * @param startedFromAuto true if that heading is a real field heading (Auto handed us the pose)
     */
    public Drivetrain(OpMode opmode, double startHeading, boolean startedFromAuto) {
        // Initialize variables
        op = opmode;
        xbox = op.gamepad1;
        rightFront = op.hardwareMap.get(DcMotorEx.class, "fR");
        leftFront = op.hardwareMap.get(DcMotorEx.class, "fL");
        leftBack = op.hardwareMap.get(DcMotorEx.class, "bL");
        rightBack = op.hardwareMap.get(DcMotorEx.class, "bR");

        // ALWAYS the alliance's forward (away from our driver station), with or without Auto: the heading is a
        // real field heading either way (from Auto, or the robot faces +x at INIT). Main sets it again at
        // START, once the alliance has been picked. Back still re-aims "forward" by hand.
        useAllianceForward();

        targetHeading = startHeading;
        lastFieldHeading = startHeading;

        // Set Zero power behavior for all 4 drive motors
        rightFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        leftFront.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        // Reverse direction of motors if needed (prolly left motors icl)
         leftFront.setDirection(DcMotorEx.Direction.REVERSE);
         leftBack.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    /**
     * "Forward" = straight away from our alliance's driver station: red +y (90), blue -y (-90).
     * Main calls this at START, because the alliance is picked in init_loop, AFTER this Drivetrain was built.
     */
    public void useAllianceForward() {
        driverForward = Math.toRadians(localizer.RED_ALLIANCE ? RED_FORWARD_DEG : BLUE_FORWARD_DEG);
    }

    /** @param fieldHeading the robot's field heading this loop (rad), from localizer output[HEADING] */
    public void update(double fieldHeading) {
        // Back button: "forward" becomes wherever the robot is facing right now.
        if (xbox.back) {
            driverForward = fieldHeading;
            holdingHeading = false; // re-lock wherever the robot is now
        }

        // Robot heading measured from the driver's forward direction
        double heading = AngleUnit.normalizeRadians(fieldHeading - driverForward);

        // Left stick as a vector: x = right, y = forward (stick y is inverted)
        double x = deadzone(xbox.left_stick_x);
        double y = deadzone(-xbox.left_stick_y);

        double[] robotVector = fieldToRobot(x, y, heading);
        double x1 = robotVector[0];
        double y1 = robotVector[1];

        double power = Math.hypot(x1, y1);
        double theta = Math.atan2(y1, x1);
        double turn = getTurn(fieldHeading);

        op.telemetry.addData("Field heading (deg)", Math.toDegrees(fieldHeading));
        op.telemetry.addData("Driver heading (deg)", Math.toDegrees(heading));

        updateDrivetrain(turn, theta, power);
    }

    /**
     * Turns "forward" by the same amount the localizer's whole heading frame just moved
     * (localizer.takeFrameShift()), so a big first Limelight fix doesn't swing the controls.
     */
    public void shiftForward(double shift) {
        driverForward = AngleUnit.normalizeRadians(driverForward + shift);
        // The held heading lives in the same frame, so move it too or the robot would spin to "fix" it
        targetHeading = AngleUnit.normalizeRadians(targetHeading + shift);
    }

    private double[] fieldToRobot(double x, double y, double heading) {
        // Rotate by -heading: [cos h  sin h; -sin h  cos h] * [x; y]
        double cos = Math.cos(heading);
        double sin = Math.sin(heading);
        double robotX = x * cos + y * sin;
        double robotY = -x * sin + y * cos;
        return new double[]{robotX, robotY};
    }

    // method to remove stick drift and small changes
    private double deadzone(double value) {
        return Math.abs(value) > DRIVE_DEADZONE ? value : 0;
    }

    /**
     * Stick moved: the driver turns the robot directly.
     * Stick released: the heading PID holds the robot at targetHeading.
     * Positive turn = clockwise (stick right), so it's the opposite sign of the CCW-positive heading.
     */
    private double getTurn(double fieldHeading) {
        double turn = computeTurn(fieldHeading);
        graphHeading(fieldHeading);
        return turn;
    }

    /**
     * Sends the heading numbers every loop (not just while holding) so the Panels graph has no gaps.
     * When the driver is turning there is no target, so target = current and error = 0.
     */
    private void graphHeading(double fieldHeading) {
        double target = holdingHeading ? targetHeading : fieldHeading;
        double error = AngleUnit.normalizeRadians(target - fieldHeading);
        op.telemetry.addData("Heading target (deg)", Math.toDegrees(target));
        op.telemetry.addData("Heading current (deg)", Math.toDegrees(fieldHeading));
        op.telemetry.addData("Heading error (deg)", Math.toDegrees(error));
        op.telemetry.addData("Heading turn rate (deg/s)", Math.toDegrees(lastTurnRate));
        op.telemetry.addData("Heading holding (1 = yes)", holdingHeading ? 1 : 0);
    }

    private double computeTurn(double fieldHeading) {
        double stick = deadzone(xbox.right_stick_x);

        // Turn rate (rad/s), so we can tell when the robot has stopped spinning
        long now = System.nanoTime();
        double dt = (lastHeadingNs == 0) ? 0 : (now - lastHeadingNs) / 1e9;
        double turnRate = dt > 0 ? AngleUnit.normalizeRadians(fieldHeading - lastFieldHeading) / dt : 0;
        lastHeadingNs = now;
        lastFieldHeading = fieldHeading;
        lastTurnRate = turnRate;

        if (!HEADING_HOLD || stick != 0) {
            // Driver is turning, change the target heading
            holdingHeading = false;
            headingPID.reset();
            return stick * TURN_FACTOR;
        }

        if (!holdingHeading) {
            if (!shouldLockHeading(turnRate) || now < noHoldUntilNs) {
                return 0; // still coasting from the driver's turn (or the heading was just reset), let it settle
            }
            targetHeading = fieldHeading;
            holdingHeading = true;
            headingPID.reset();
        }

        // Re-read the gains every loop so Panels edits apply immediately
        headingPID.setConstants(Kp, Ki, Kd, max_Integral);
        double error = AngleUnit.normalizeRadians(targetHeading - fieldHeading);
        double turn = -headingPID.update(error);
        turn = Math.max(-max_power, Math.min(max_power, turn));
        return turn;
    }

    /**
     * Called each loop after the driver lets go of the right stick, until it returns true.
     * Returning true locks the robot's CURRENT heading as the one the PID holds.
     * @param turnRate how fast the robot is spinning right now (rad/s, CCW positive)
     */
    private boolean shouldLockHeading(double turnRate) {
        // Slow enough that the leftover coast is a fraction of a degree
        return Math.abs(turnRate) < Math.toRadians(LOCK_RATE_DEG_PER_S);
    }

    public void updateDrivetrain(double turn, double theta, double power) {
        double sin = Math.sin(theta - Math.PI / 4);
        double cos = Math.cos(theta - Math.PI / 4);
        double max = Math.max(Math.abs(sin), Math.abs(cos));

        double leftFrontPower = power * cos / max + turn;
        double rightFrontPower = power * sin / max - turn;
        double leftBackPower = power * sin / max + turn;
        double rightBackPower = power * cos / max - turn;

        double maxPower = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower)),
                        Math.max(Math.abs(leftBackPower), Math.abs(rightBackPower))
                )
        );

        leftFrontPower /= maxPower;
        rightFrontPower /= maxPower;
        leftBackPower /= maxPower;
        rightBackPower /= maxPower;

        leftFront.setPower(leftFrontPower * powerFactor);
        rightFront.setPower(rightFrontPower * powerFactor);
        leftBack.setPower(leftBackPower * powerFactor);
        rightBack.setPower(rightBackPower * powerFactor);
    }
}
