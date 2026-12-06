package org.firstinspires.ftc.teamcode.Helper;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/**
 * Measures the turret for real, in one go:
 *   CENTER_POSITION     servo position where the turret faces robot forward
 *   DIRECTION           which way a bigger servo position turns it
 *   GEAR_RATIO          how far the turret really turns (fixes the aim over-rotating)
 *   FEEDBACK_V_FORWARD / FEEDBACK_V_LEFT90   the feedback wire's volts at those two angles
 *
 * gamepad1:
 *   bumpers         move the servos a BIG step (about 6 deg)
 *   dpad up / down  move the servos a SMALL step (about 0.6 deg)
 *   A               record: turret facing exactly robot FORWARD
 *   Y               record: turret facing exactly 90 deg LEFT (square to the robot's left side)
 *   X               apply the results to Turret now (lasts until the app restarts: copy them into Turret.java)
 *   B               go back to the current CENTER_POSITION
 */
@TeleOp(name = "Turret Calibrate", group = "Test")
public class TurretCalibrate extends OpMode {

    public static double BIG_STEP = 0.02;
    public static double SMALL_STEP = 0.002;

    Turret turret;
    GamepadHelper pad;
    double position;

    double fwdPos = Double.NaN, fwdVolts = Double.NaN;
    double leftPos = Double.NaN, leftVolts = Double.NaN;
    String applied = "";

    @Override
    public void init() {
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);
        turret = new Turret(this);
        pad = new GamepadHelper(this);
        position = Turret.CENTER_POSITION;
        telemetry.addData("Feedback wire", turret.hasFeedbackWire() ? "found (turretAnalog)"
                : "NOT FOUND: add an Analog Input named turretAnalog to the robot config");
        telemetry.addLine("Press START. The turret moves to CENTER_POSITION.");
        telemetry.update();
    }

    @Override
    public void loop() {
        pad.update();
        if (pad.edge.get("right_bumper") == 1) position += BIG_STEP;
        if (pad.edge.get("left_bumper") == 1)  position -= BIG_STEP;
        if (pad.edge.get("dpad_up") == 1)      position += SMALL_STEP;
        if (pad.edge.get("dpad_down") == 1)    position -= SMALL_STEP;
        if (pad.edge.get("b") == 1)            position = Turret.CENTER_POSITION;
        position = Math.max(0, Math.min(1, position));
        turret.setPosition(position);

        double volts = turret.readFeedbackVolts();
        if (pad.edge.get("a") == 1) { fwdPos = position;  fwdVolts = volts; }
        if (pad.edge.get("y") == 1) { leftPos = position; leftVolts = volts; }

        boolean haveBoth = !Double.isNaN(fwdPos) && !Double.isNaN(leftPos) && Math.abs(leftPos - fwdPos) > 0.01;
        double direction = haveBoth ? Math.signum(leftPos - fwdPos) : Double.NaN;
        double gearRatio = haveBoth ? 90 / (Math.abs(leftPos - fwdPos) * Turret.SERVO_TRAVEL_DEG) : Double.NaN;

        if (pad.edge.get("x") == 1 && haveBoth) {
            Turret.CENTER_POSITION = fwdPos;
            Turret.DIRECTION = direction;
            Turret.GEAR_RATIO = gearRatio;
            if (!Double.isNaN(fwdVolts) && !Double.isNaN(leftVolts)) {
                Turret.FEEDBACK_V_FORWARD = fwdVolts;
                Turret.FEEDBACK_V_LEFT90 = leftVolts;
            }
            applied = "APPLIED (until the app restarts). Copy these into Turret.java.";
        }

        telemetry.addData("Servo position", "%.3f", position);
        telemetry.addData("Feedback volts", turret.hasFeedbackWire() ? String.format("%.3f", volts) : "no wire");
        telemetry.addData("A  forward", Double.isNaN(fwdPos) ? "-- not recorded"
                : String.format("pos %.3f   volts %.3f", fwdPos, fwdVolts));
        telemetry.addData("Y  left 90", Double.isNaN(leftPos) ? "-- not recorded"
                : String.format("pos %.3f   volts %.3f", leftPos, leftVolts));

        if (haveBoth) {
            telemetry.addLine("---- Put these in Turret.java ----");
            telemetry.addData("CENTER_POSITION", "%.3f   (now %.3f)", fwdPos, Turret.CENTER_POSITION);
            telemetry.addData("DIRECTION", "%.0f   (now %.0f)", direction, Turret.DIRECTION);
            telemetry.addData("GEAR_RATIO", "%.3f   (now %.3f)", gearRatio, Turret.GEAR_RATIO);
            if (!Double.isNaN(fwdVolts) && !Double.isNaN(leftVolts)) {
                telemetry.addData("FEEDBACK_V_FORWARD", "%.3f", fwdVolts);
                telemetry.addData("FEEDBACK_V_LEFT90", "%.3f", leftVolts);
            }
            telemetry.addLine(applied.isEmpty() ? "X = apply now" : applied);
        }

        // Once calibrated: the angle the wire says, to check against a protractor at a few spots
        if (turret.hasFeedbackWire() && Turret.feedbackCalibrated() && !Double.isNaN(volts)) {
            telemetry.addData("Wire says (deg)", "%.1f", Math.toDegrees(Turret.voltsToAngle(volts)));
        }
        telemetry.update();
    }
}
