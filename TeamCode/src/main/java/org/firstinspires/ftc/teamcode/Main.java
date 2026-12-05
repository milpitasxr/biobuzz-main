package org.firstinspires.ftc.teamcode;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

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

    GamepadHelper xbox;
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

        xbox = new GamepadHelper(this);
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pin");
        // tryGet: null if the Limelight isn't in the config, and the localizer then runs on the Pinpoint alone
        limelight = hardwareMap.tryGet(Limelight3A.class, "lime");
        voltageSensors = hardwareMap.getAll(VoltageSensor.class); // one per hub

        // initialize subsystems
        // localizer first: it sets the Pinpoint's starting pose, which the Drivetrain reads as "forward"
        localize = new localizer(pinpoint, limelight); // the actual goated class
        dt = new Drivetrain(this, localize.currentHeading(), localize.startedFromAuto); // field centric
        intake = new Intake(this, xbox);    // X = stop, A = intake, B = outtake, Y = shoot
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
        telemetry.update();
    }

    @Override
    public void start() {
        localizer.chooseTarget(); // lock in the init choice (also picks up Panels edits made during init)
    }

    @Override
    public void loop() {
        // Read once per loop to update shi
        xbox.update();
        // gamepad1 START: zero the Pinpoint + recalibrate its IMU. Robot must be STILL (~0.5 s freeze).
        if (xbox.edge.get("start") == 1) localize.resetPinpointAndImu();
        // Turret first: the localizer needs to know where the camera (on the turret) is pointing
        turret.update();
        // robotX, robotY, robotHeading, turretTargetHeading, distanceToGoal
        localizeOut = localize.update(turret.getAngle(), turret.isSettled());
        // Only aim once the pose is real (Limelight fixed it, or Auto handed it over). Before that, face forward
        // so the camera looks where the driver points the robot.
        boolean poseIsReal = localize.isLocalized() || localize.startedFromAuto;
        turret.aimAt(poseIsReal ? localizeOut[localizer.TURRET_ANGLE] : 0);
        // Left LED: green Pinpoint + Limelight, blue Pinpoint only, off nothing.
        // Right LED: purple shooting, green 4 balls + flywheel on, cyan 4 balls + flywheel off, red not 4 balls.
        // "Shooting" = feed running into a spinning flywheel (Y with the flywheel on).
        boolean shooting = intake.isShooting() && shoot.runFlywheel;
        turret.setLeds(localize.localizationState(), intake.isFull(), shoot.runFlywheel, shooting);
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
        // Tune Intake.FULL_CURRENT_AMPS from this: note the amps with 0-3 balls vs 4 while intaking
        telemetry.addData("Intake current (A)", "%.2f  (4-ball threshold %.2f)  full: %s",
                intake.getIntakeAmps(), Intake.FULL_CURRENT_AMPS, intake.isFull());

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
