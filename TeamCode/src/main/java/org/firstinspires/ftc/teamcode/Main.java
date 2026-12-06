package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Helper.GamepadHelper;
import org.firstinspires.ftc.teamcode.Helper.Turret;

import java.util.List;

@TeleOp
public class Main extends OpMode {
    Drivetrain dt;
    Intake intake;
    localizer localize;
    Shooter shoot;
    Turret turret;

    GamepadHelper xbox;   // gamepad1 (driver): drive, intake/outtake/shoot, flywheel
    GamepadHelper xbox2;  // gamepad2 (operator): scraper positions + fallbacks
    Fallbacks fallbacks;  // gamepad2, only while BOTH triggers are held: turret by hand, corner reset, fixed shot
    GoBildaPinpointDriver pinpoint;
    Limelight3A limelight;


    double[] localizeOut = new double[5];
    public double batteryVoltage = Double.MAX_VALUE;
    List<VoltageSensor> voltageSensors;


    @Override
    public void init() {
        // Every telemetry.addData from here on (Main and every subsystem's op.telemetry) goes to BOTH
        // the Driver Hub and Panels, where number lines can be graphed. Must be the first line of init.
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        xbox = new GamepadHelper(this);             // gamepad1
        xbox2 = new GamepadHelper(this, gamepad2);  // gamepad2
        fallbacks = new Fallbacks(this, xbox2);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pin");
        // tryGet: null if the Limelight isn't in the config, and the localizer then runs on the Pinpoint alone
        limelight = hardwareMap.tryGet(Limelight3A.class, "lime");
        voltageSensors = hardwareMap.getAll(VoltageSensor.class); // one per hub

        // initialize subsystems
        // localizer first: it sets the Pinpoint's starting pose, which the Drivetrain reads as "forward"
        localize = new localizer(pinpoint, limelight); // the actual goated class
        dt = new Drivetrain(this, localize.currentHeading(), localize.startedFromAuto); // field centric
        // gamepad1: X = stop, A = intake, B = outtake, Y = shoot.
        // gamepad2 dpad: up = scraper up, down = scraper down (scraper only), left = emergency
        intake = new Intake(this, xbox, xbox2);
        intake.scraperUp();                 // scraper always starts UP (moves as soon as INIT is pressed)
        turret = new Turret(this);
        turret.aimAt(0); // face forward until we know where we are
        shoot = new Shooter(this, xbox);    // gamepad1 dpad right = flywheel on/off
    }

    /** Before START: pick the alliance (gamepad1). Red aims at RED_SCORE, blue at BLUE_SCORE. */
    @Override
    public void init_loop() {
        xbox.update();
        if (xbox.edge.get("b") == 1) localizer.RED_ALLIANCE = true;          // B is red
        if (xbox.edge.get("x") == 1) localizer.RED_ALLIANCE = false;         // X is blue
        localizer.chooseTarget();

        telemetry.addData("ALLIANCE", "%s   (gamepad1: B = red, X = blue)", localizer.RED_ALLIANCE ? "RED" : "BLUE");
        telemetry.addData("Aiming at", localizer.targetName());
        // Did Auto hand over where it left the robot? If not, the robot must face +x right now.
        if (localize.startedFromAuto) {
            telemetry.addData("Start pose", "FROM AUTO: x %.0f  y %.0f mm, heading %.0f deg",
                    localize.startPose.getX(DistanceUnit.MM), localize.startPose.getY(DistanceUnit.MM),
                    localize.startPose.getHeading(AngleUnit.DEGREES));
        } else {
            telemetry.addData("Start pose", "none from Auto: (0, 0), robot must face +x (heading %.0f)",
                    localizer.START_HEADING_DEG);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        localizer.chooseTarget(); // lock in the init choice (also picks up Panels edits made during init)
        // Field-centric "forward" = away from our driver station (red +y, blue -y), with or without Auto.
        // The alliance was only just picked (init_loop), after the Drivetrain was built, so set it now.
        dt.useAllianceForward();
        // Flywheel spins up (ramped, see Shooter.SPINUP_RATE) as soon as START is pressed; dpad right still
        // toggles it. Turn off in Panels: Shooter -> ON_AT_START.
        shoot.runFlywheel = Shooter.ON_AT_START;
    }

    @Override
    public void loop() {
        // Read once per loop to update shi
        xbox.update();
        xbox2.update();
        // gamepad1 START: zero the Pinpoint + recalibrate its IMU. Robot must be STILL (~0.5 s freeze).
        if (xbox.edge.get("start") == 1) localize.resetPinpointAndImu();
        // gamepad2 fallbacks (nothing happens unless BOTH gamepad2 triggers are held). See Fallbacks.java.
        fallbacks.update(localize, turret, shoot, dt);
        // Turret first: the localizer needs to know where the camera (on the turret) is pointing
        turret.update();
        // robotX, robotY, robotHeading, turretTargetHeading, distanceToGoal
        localizeOut = localize.update(turret.getAngle(), turret.isSettled());
        // Only aim once the pose is real (Limelight fixed it, Auto handed it over, or a gamepad2 corner reset).
        // Before that, face forward so the camera looks where the driver points the robot.
        // Gamepad2 turret-by-hand fallback overrides all of it.
        boolean poseIsReal = localize.isLocalized() || localize.startedFromAuto || localize.poseSetByHand;
        double autoAim = poseIsReal ? localizeOut[localizer.TURRET_ANGLE] : 0;
        turret.aimAt(fallbacks.manualTurret ? fallbacks.manualTurretAngle : autoAim);
        // Left LED: RED turret at the edge of its travel, else green Pinpoint + Limelight, blue Pinpoint only, off.
        // Right LED: purple shooting, FLASHING RED flywheel on but not at the table's speed, green 4 balls +
        // at speed, cyan 4 balls + flywheel off, red not 4 balls. (Every color: Turret.setLeds.)
        // "Shooting" = feed running into a spinning flywheel (Y with the flywheel on).
        boolean shooting = intake.isShooting() && shoot.runFlywheel;
        turret.setLeds(localize.localizationState(), turret.isAtEdge(),
                intake.isFull(), shoot.runFlywheel, shoot.atSpeed, shooting);
        getBatVolts();

        // update da subsystems
        dt.shiftForward(localize.takeFrameShift()); // keep "forward" steady if the heading frame jumped
        dt.update(localizeOut[localizer.HEADING]);  // drive with the localizer's field heading
        intake.updateIntake();
        // shooter needs current battery voltage and the distance to the shooter
        shoot.updateShooter(batteryVoltage, localizeOut[localizer.DISTANCE]);


        // LOCALIZER-ONLY telemetry: throw away every line the subsystems added this loop
        // (drivetrain, intake, shooter), then show just the localizer. Delete clear() to get them back.
        telemetry.clear();
        localize.addTelemetry(telemetry);
        telemetry.addData("Turret now / cmd (deg)", "%.1f / %.1f%s",
                Math.toDegrees(turret.getAngle()), Math.toDegrees(turret.getCommandedAngle()),
                turret.isSettled() ? "" : "  (moving)");
        telemetry.addData("Turret servo pos", "%.3f", Turret.angleToPosition(turret.getCommandedAngle()));
        // Feedback wire: is the angle above REAL (measured) or the time-based guess?
        if (!turret.hasFeedbackWire()) {
            telemetry.addData("Turret angle source", "ESTIMATE (no turretAnalog in config)");
        } else if (!Turret.feedbackCalibrated()) {
            telemetry.addData("Turret angle source", "ESTIMATE (wire %.3f V, run Turret Calibrate)",
                    turret.getFeedbackVolts());
        } else {
            telemetry.addData("Turret angle source", "%s  wire %.3f V  real %.1f  guess %.1f",
                    turret.isUsingFeedback() ? "MEASURED" : "ESTIMATE (USE_FEEDBACK off)",
                    turret.getFeedbackVolts(), Math.toDegrees(turret.getMeasuredAngle()),
                    Math.toDegrees(turret.getEstimatedAngle()));
        }
        // Shot table: what the shooter is asking for at this distance (Shooter.USE_SHOT_TABLE)
        double dist = localizeOut[localizer.DISTANCE];
        telemetry.addData("Shot", "%.0f mm -> %.0f ticks/s, hood %.0f us   (flywheel now %.0f)%s",
                dist, shoot.getVelocity(dist), shoot.getHoodAngle(dist), shoot.getMeasuredVelocity(),
                shoot.fixedShotFallback ? "  [FALLBACK fixed shot]"
                        : Shooter.USE_SHOT_TABLE ? "" : "  [table OFF: fixed Vel/hoodAng]");
        telemetry.addData("Fallbacks (gamepad2)", fallbacks.status(shoot));
        // Tune Intake.STOP_CURRENT_AMPS from this: note the amps with 3 balls vs 4 while intaking
        telemetry.addData("Intake current (A)", "%.2f  (cutoff %.1f)  full: %s",
                intake.getIntakeAmps(), Intake.STOP_CURRENT_AMPS, intake.isFull());
        if (intake.getCutoffCount() > 0) {
            telemetry.addData("Intake CUTOFF", "fired %d time(s), last at %.2f A",
                    intake.getCutoffCount(), intake.getLastCutoffAmps());
        }

        // Send telemetry once per loop so subsystems don't overwrite each other
        telemetry.update();
    }

    void getBatVolts(){
        double total = 0;
        for (VoltageSensor sensor : voltageSensors) {
            total += sensor.getVoltage();
        }
        batteryVoltage = total / voltageSensors.size();
    }
}
