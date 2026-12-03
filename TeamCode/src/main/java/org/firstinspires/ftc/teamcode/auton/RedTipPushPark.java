package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Helper.GamepadHelper;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shooter;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import java.util.List;

/**
 * Red auto from the Pedro Pathing Visualizer: launch preloads, garden pickup, second flower,
 * alliance flower, then push the partner and park. 12 paths, about 29 s in the visualizer.
 *
 * Place the robot at (55, 9) facing 90 deg (Pedro coordinates) before INIT.
 *
 * Three OpModes share this code (same start, shooter, intake, lights and Panels settings); see Routine:
 *   "Red Tip Push Park"           this class: 2.5 tips, 4th launch at the SCORE cell from the first launch spot.
 *   "Red 2 Tip Push Park"         RedTwoTipPushPark: stops after the 3rd launch (tip 2), then pushes and parks.
 *   "Red Tip Failsafe Push Park"  RedTipFailsafePushPark: 4th launch at the same cell as launches 2-3, from the
 *                                 second launch spot, to make up for misses on tip 2.
 *
 * The flywheel PID holds Shooter.Vel from START until the last launch, so it's already at speed when the
 * robot reaches each launch spot. Launches don't wait for it: they just feed the balls through
 * (Intake.shoot) for LAUNCH_MS. The intake runs from the start of each pickup path until the next
 * launch, the same as pressing A and then Y in TeleOp.
 * The turret isn't used: the path headings at the launch spots (85 / 275 deg) aim the robot.
 *
 * Both status lights ("leftLED", "rightLED") show the same color, so you can see what the auto is doing:
 *   off = just driving, green = intake running, blue = feeding balls into the shooter,
 *   red = feeding, but the flywheel was under speed when feeding started (that launch was probably short).
 */
@Configurable
@Autonomous(name = "Red Tip Push Park", group = "Pedro", preselectTeleOp = "Main")
public class RedTipPushPark extends OpMode {

    // ---------------- Panels settings (group "RedTipPushPark") ----------------
    // Times are read when you press START, so change them during INIT (or before). DRIVE_SPEED and the
    // light colors apply live, even mid-auto. Panels edits are lost when the robot app restarts:
    // copy the values you like back into this file.

    // Drive speed for every path, as a fraction of the robot's top speed (0.5 = half speed, 1 = full speed).
    public static double DRIVE_SPEED = 1.0;
    // How long the intake + transfer feed balls into the shooter at each launch spot (ms).
    public static double LAUNCH_MS = 2000;
    // How long the robot sits still with the intake running at the end of each pickup path (ms).
    public static double INTAKE_WAIT_MS = 800;
    // How close to Shooter.Vel (ticks/sec) the flywheel must be to count as "at speed" (blue vs red light).
    public static double SPEED_TOLERANCE = 50;

    // Light colors (goBILDA RGB light position 0-1). Tweak here if a color looks wrong on the robot.
    public static double LIGHT_INTAKE = 0.500;      // green
    public static double LIGHT_SHOOT = 0.611;       // blue
    public static double LIGHT_SHOOT_SLOW = 0.277;  // red
    public static double LIGHT_OFF = 0.0;           // off

    private enum Lights { OFF, INTAKE, SHOOT, SHOOT_SLOW }
    private Lights lights = Lights.OFF;
    private ServoImplEx leftLight, rightLight; // null if they aren't in the robot config

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private List<VoltageSensor> voltageSensors;

    private final ElapsedTime autoTimer = new ElapsedTime();
    private String currentStep = "Waiting for START";

    // =====================================================================================
    // Poses and paths: pasted from the Pedro Pathing Visualizer export.
    // If you change the auto in the visualizer, paste the new export over this section.
    // =====================================================================================

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(55, 9, 90);
    private final Pose preloadlaunch = poseFactory.of(55, 20.5, 85);
    private final Pose gardenpickup = poseFactory.of(8.5, 11, -90);
    private final Pose gardenpickupControl1 = poseFactory.of(30, 21, 0);
    private final Pose gardenpickupControl2 = poseFactory.of(8.5, 26, 0);
    private final Pose gardenpickupSegment1Start = poseFactory.of(8.5, 11, 85);
    private final Pose gardenpickupSegment1End = poseFactory.of(8.5, 11, 270);
    private final Pose gardenpickupSegment2Heading = poseFactory.of(8.5, 11, 270);
    private final Pose gardentosecondlaunchStart = poseFactory.of(8.5, 11, 270);
    private final Pose gardentosecondlaunch = poseFactory.of(55, 121, 275);
    // Control points moved away from the hive (was 36,32 / 46,69 / 9,109): ~8 in of clearance instead of ~3
    private final Pose gardentosecondlaunchControl1 = poseFactory.of(34, 34, 0);
    private final Pose gardentosecondlaunchControl2 = poseFactory.of(42, 78, 0);
    private final Pose gardentosecondlaunchControl3 = poseFactory.of(5, 123, 0);
    private final Pose tosecondflowerStart = poseFactory.of(55, 121, 275);
    private final Pose tosecondflower = poseFactory.of(47.2, 114, 90);
    private final Pose intakesecondflower = poseFactory.of(47.2, 121.5, 90);
    private final Pose backoffsecondflower = poseFactory.of(47.2, 114, 90);
    private final Pose backtosecondlaunchStart = poseFactory.of(47.2, 114, 90);
    private final Pose backtosecondlaunch = poseFactory.of(55, 121, 275);
    private final Pose toallianceflower = poseFactory.of(28, 47.2, 180);
    // Control points moved away from the hive (was 8,109 / 47,89 / 26,58): ~8 in of clearance instead of ~5
    private final Pose toallianceflowerControl1 = poseFactory.of(1, 115, 0);
    private final Pose toallianceflowerControl2 = poseFactory.of(50, 85, 0);
    private final Pose toallianceflowerControl3 = poseFactory.of(19, 53, 0);
    private final Pose toallianceflowerSegment1Heading = poseFactory.of(28, 47.2, 275);
    private final Pose toallianceflowerSegment2Start = poseFactory.of(28, 47.2, 275);
    private final Pose toallianceflowerSegment2End = poseFactory.of(28, 47.2, 180);
    private final Pose intakeallianceflower = poseFactory.of(20, 47.2, 180);
    private final Pose backtofirstlaunchStart = poseFactory.of(20, 47.2, 180);
    private final Pose backtofirstlaunch = poseFactory.of(55, 20.5, 85);
    private final Pose backtofirstlaunchControl1 = poseFactory.of(30, 47.2, 0);
    private final Pose backtofirstlaunchControl2 = poseFactory.of(36, 20.5, 0);
    private final Pose topushline = poseFactory.of(11, 65, -90);
    // Control points moved away from the hive corner (was 34,34 / 22,66): ~9 in of clearance instead of ~5
    private final Pose topushlineControl1 = poseFactory.of(31, 28, 0);
    private final Pose topushlineControl2 = poseFactory.of(20, 63, 0);
    private final Pose topushlineSegment1Start = poseFactory.of(11, 65, 85);
    private final Pose topushlineSegment1End = poseFactory.of(11, 65, 270);
    private final Pose topushlineSegment2Heading = poseFactory.of(11, 65, 270);
    private final Pose pushpartnerandpark = poseFactory.of(11, 92, 270);

    // 2-tip auto only (RedTwoTipPushPark): from the second launch spot down the hive's left side, then
    // across under the partner to the push line. About 7 in from the hive and 4 in from the partner
    // (16 in robot, partner where the visualizer save puts it). Not part of the visualizer export.
    private final Pose hivesidelow = poseFactory.of(30, 62, 270);
    private final Pose secondlaunchtohivesideControl1 = poseFactory.of(30, 124, 0);
    private final Pose secondlaunchtohivesideControl2 = poseFactory.of(30, 110, 0);

    // Failsafe auto only (RedTipFailsafePushPark): back off the alliance flower, then the "to alliance flower"
    // curve run backwards to the second launch spot, turning to 275 while still near the flower.
    // Same hive / partner clearance as that curve (about 8 in / 2 in).
    private final Pose backoffallianceflower = poseFactory.of(28, 47.2, 180);

    public Path preloadlaunch() {
        return Paths.line(start, preloadlaunch).linear(start, preloadlaunch);
    }

    public Path gardenpickup() {
        return Paths.curve(preloadlaunch, gardenpickupControl1, gardenpickupControl2, gardenpickup).heading(Interpolator.piecewise().until(0.7, Interpolator.linear(gardenpickupSegment1Start, gardenpickupSegment1End)).until(1, Interpolator.constant(gardenpickupSegment2Heading)));
    }

    public Path gardentosecondlaunch() {
        return Paths.curve(gardentosecondlaunchStart, gardentosecondlaunchControl1, gardentosecondlaunchControl2, gardentosecondlaunchControl3, gardentosecondlaunch).linear(gardentosecondlaunchStart, gardentosecondlaunch);
    }

    public Path tosecondflower() {
        return Paths.line(tosecondflowerStart, tosecondflower).linear(tosecondflowerStart, tosecondflower);
    }

    public Path intakesecondflower() {
        return Paths.line(tosecondflower, intakesecondflower).constant(intakesecondflower);
    }

    public Path backoffsecondflower() {
        return Paths.line(intakesecondflower, backoffsecondflower).constant(backoffsecondflower);
    }

    public Path backtosecondlaunch() {
        return Paths.line(backtosecondlaunchStart, backtosecondlaunch).linear(backtosecondlaunchStart, backtosecondlaunch);
    }

    public Path toallianceflower() {
        return Paths.curve(backtosecondlaunch, toallianceflowerControl1, toallianceflowerControl2, toallianceflowerControl3, toallianceflower).heading(Interpolator.piecewise().until(0.72, Interpolator.constant(toallianceflowerSegment1Heading)).until(1, Interpolator.linear(toallianceflowerSegment2Start, toallianceflowerSegment2End)));
    }

    public Path intakeallianceflower() {
        return Paths.line(toallianceflower, intakeallianceflower).constant(intakeallianceflower);
    }

    public Path backtofirstlaunch() {
        return Paths.curve(backtofirstlaunchStart, backtofirstlaunchControl1, backtofirstlaunchControl2, backtofirstlaunch).linear(backtofirstlaunchStart, backtofirstlaunch);
    }

    public Path topushline() {
        return Paths.curve(backtofirstlaunch, topushlineControl1, topushlineControl2, topushline).heading(Interpolator.piecewise().until(0.6, Interpolator.linear(topushlineSegment1Start, topushlineSegment1End)).until(1, Interpolator.constant(topushlineSegment2Heading)));
    }

    public Path pushpartnerandpark() {
        return Paths.line(topushline, pushpartnerandpark).constant(pushpartnerandpark);
    }

    public Path secondlaunchtohiveside() {
        return Paths.curve(backtosecondlaunch, secondlaunchtohivesideControl1, secondlaunchtohivesideControl2, hivesidelow).linear(backtosecondlaunch, hivesidelow);
    }

    public Path hivesidetopushline() {
        return Paths.line(hivesidelow, topushline).constant(topushline);
    }

    public Path backoffallianceflower() {
        return Paths.line(intakeallianceflower, backoffallianceflower).constant(backoffallianceflower);
    }

    public Path allianceflowertosecondlaunch() {
        return Paths.curve(backoffallianceflower, toallianceflowerControl3, toallianceflowerControl2, toallianceflowerControl1, backtosecondlaunch).heading(Interpolator.piecewise().until(0.28, Interpolator.linear(backoffallianceflower, backtosecondlaunch)).until(1, Interpolator.constant(backtosecondlaunch)));
    }

    // =====================================================================================
    // The auto routine: paths in visualizer order, with the mechanism actions between them.
    // =====================================================================================

    /** The three versions of this auto. Each OpMode class picks one by overriding routine(). */
    protected enum Routine {
        /** Red Tip Push Park: 4th launch from the first launch spot at the SCORE cell (half of a third tip). */
        TWO_AND_A_HALF_TIPS,
        /** Red 2 Tip Push Park: stop scoring after the 3rd launch (tip 2), then push the partner and park. */
        TWO_TIPS,
        /** Red Tip Failsafe Push Park: 4th launch from the second launch spot at the SAME cell as launches 2-3,
         *  so it makes up for any balls that missed tip 2. If tip 2 already happened, those 4 are spare. */
        FAILSAFE
    }

    protected Routine routine() {
        return Routine.TWO_AND_A_HALF_TIPS;
    }

    private Command autoRoutine() {
        switch (routine()) {
            case TWO_TIPS:
                return sequential(
                        tipsOneAndTwo(),
                        parkFromSecondLaunch()
                );
            case FAILSAFE:
                return sequential(
                        tipsOneAndTwo(),
                        allianceFlower(),
                        // Back to the SECOND launch spot (not the first) and fire at the same cell as launches 2-3
                        drive("Back off alliance flower", backoffallianceflower()),
                        drive("Alliance flower to second launch", allianceflowertosecondlaunch()),
                        launch(),
                        parkFromSecondLaunch()
                );
            default:
                return sequential(
                        tipsOneAndTwo(),
                        allianceFlower(),
                        // 4th launch from the first launch spot, at the SCORE cell
                        drive("Back to first launch", backtofirstlaunch()),
                        launch(),

                        // Scoring done: spin down, push the partner and park
                        instant(() -> shooter.runFlywheel = false),
                        drive("To push line", topushline()),
                        drive("Push partner and park", pushpartnerandpark()),
                        instant(() -> currentStep = "Done")
                );
        }
    }

    /** Alliance flower pickup (2.5 and failsafe): drive to it, intake on, drive in, wait. */
    private Command allianceFlower() {
        return sequential(
                drive("To alliance flower", toallianceflower()),
                intakeOn(),
                drive("Intake alliance flower", intakeallianceflower()),
                waitMs(INTAKE_WAIT_MS)
        );
    }

    /** From the second launch spot (2-tip and failsafe): spin down, down the hive's left side, push the partner and park. */
    private Command parkFromSecondLaunch() {
        return sequential(
                instant(() -> shooter.runFlywheel = false),
                drive("Down the hive's left side", secondlaunchtohiveside()),
                drive("Across to push line", hivesidetopushline()),
                drive("Push partner and park", pushpartnerandpark()),
                instant(() -> currentStep = "Done")
        );
    }

    /** Steps 1-4, the same in both autos: preload launch, garden, second flower. Ends at the second launch spot. */
    private Command tipsOneAndTwo() {
        return sequential(
                // 1. Launch the preloads
                drive("Preload launch", preloadlaunch()),
                launch(),

                // 2. Sweep the garden with the intake running
                intakeOn(),
                drive("Garden pickup", gardenpickup()),
                waitMs(INTAKE_WAIT_MS),

                // 3. Long curve up to the second launch spot
                drive("Garden to second launch", gardentosecondlaunch()),
                launch(),

                // 4. Second flower: line up, drive in with the intake, back off, launch again
                drive("To second flower", tosecondflower()),
                intakeOn(),
                drive("Intake second flower", intakesecondflower()),
                waitMs(INTAKE_WAIT_MS),
                drive("Back off second flower", backoffsecondflower()),
                drive("Back to second launch", backtosecondlaunch()),
                launch()
        );
    }

    /** Follows one path and shows its name on telemetry while it runs. */
    private Command drive(String name, Path path) {
        return sequential(
                instant(() -> currentStep = name),
                follow(follower, path)
        );
    }

    /** Feeds the balls for LAUNCH_MS right away (the flywheel is already spinning), then stops the rollers. */
    private Command launch() {
        return sequential(
                instant(() -> {
                    currentStep = "Launching";
                    // Red instead of blue if the flywheel was under speed when feeding started
                    lights = flywheelAtSpeed() ? Lights.SHOOT : Lights.SHOOT_SLOW;
                    intake.shoot();
                }),
                waitMs(LAUNCH_MS),
                instant(() -> {
                    intake.stop();
                    lights = Lights.OFF;
                })
        );
    }

    /** Runs the intake rollers (transfer off), the same as A in TeleOp. */
    private Command intakeOn() {
        return instant(() -> {
            intake.intake();
            lights = Lights.INTAKE;
        });
    }

    /** Both lights show the same color; reads the Panels values every loop so edits show right away. */
    private void showLights() {
        double color;
        switch (lights) {
            case INTAKE:     color = LIGHT_INTAKE; break;
            case SHOOT:      color = LIGHT_SHOOT; break;
            case SHOOT_SLOW: color = LIGHT_SHOOT_SLOW; break;
            default:         color = LIGHT_OFF; break;
        }
        if (leftLight != null) leftLight.setPosition(color);
        if (rightLight != null) rightLight.setPosition(color);
    }

    /** Pedro's maxPathSpeed = fraction of top speed. 1 or more means no limit (Pedro's default). */
    private void applyDriveSpeed() {
        double limit = DRIVE_SPEED >= 1.0 ? Double.POSITIVE_INFINITY : Range.clip(DRIVE_SPEED, 0.1, 1.0);
        Constants.foresightConfig.maxPathSpeed.set(limit);
    }

    private ServoImplEx initLight(String name) {
        ServoImplEx light = hardwareMap.tryGet(ServoImplEx.class, name);
        if (light != null) {
            light.setPwmRange(new PwmControl.PwmRange(500, 2500)); // same range as Turret's lights
            light.setPwmEnable();
        }
        return light;
    }

    private boolean flywheelAtSpeed() {
        return Math.abs(Shooter.Vel - shooter.getMeasuredVelocity()) < SPEED_TOLERANCE;
    }

    // =====================================================================================
    // OpMode
    // =====================================================================================

    @Override
    public void init() {
        // Driver Hub + Panels telemetry, the same as TeleOp
        telemetry = new JoinedTelemetry(PanelsTelemetry.INSTANCE.getFtcTelemetry(), telemetry);

        // The scheduler is static: clear anything left over from the last OpMode
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        // The subsystems take a GamepadHelper, but Auto never calls its update(), so no button ever fires.
        GamepadHelper xbox = new GamepadHelper(this);
        intake = new Intake(this, xbox);
        shooter = new Shooter(this, xbox);
        voltageSensors = hardwareMap.getAll(VoltageSensor.class);

        leftLight = initLight("leftLED");
        rightLight = initLight("rightLED");
        lights = Lights.OFF;
        showLights();
    }

    @Override
    public void init_loop() {
        // Keep the localizer running so the drive team can check the robot was placed at the start pose
        follower.update();
        Pose pose = follower.pose();
        telemetry.addData("Place robot at", "x 55.0  y 9.0  heading 90");
        telemetry.addData("Robot reads", "x %.1f  y %.1f  heading %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        applyDriveSpeed();
        autoTimer.reset();
        shooter.runFlywheel = true; // PID holds Shooter.Vel from here until after the last launch
        Scheduler.schedule(autoRoutine());
    }

    @Override
    public void loop() {
        applyDriveSpeed(); // picks up Panels edits live

        // Follower first, then the commands that read it
        follower.update();
        Scheduler.execute();
        showLights();

        Pose pose = follower.pose();
        PoseStorage.save(pose);

        telemetry.addData("Step", currentStep);
        telemetry.addData("Lights", lights);
        telemetry.addData("Drive speed", DRIVE_SPEED >= 1.0 ? "full" : String.format("%.0f%%", 100 * Range.clip(DRIVE_SPEED, 0.1, 1.0)));
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        telemetry.addData("Pose", "x %.1f  y %.1f  heading %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Flywheel at speed", flywheelAtSpeed());

        shooter.updateShooter(batteryVoltage(), 0); // distance is unused: Shooter runs at its fixed Vel / hoodAng

        telemetry.update();
    }

    @Override
    public void stop() {
        // The Pedro config is shared and static: put the speed limit back so other Pedro OpModes run at full speed
        Constants.foresightConfig.maxPathSpeed.set(Double.POSITIVE_INFINITY);
        lights = Lights.OFF;
        showLights();
    }

    private double batteryVoltage() {
        double total = 0;
        for (VoltageSensor sensor : voltageSensors) {
            total += sensor.getVoltage();
        }
        return voltageSensors.isEmpty() ? 12.0 : total / voltageSensors.size();
    }
}
