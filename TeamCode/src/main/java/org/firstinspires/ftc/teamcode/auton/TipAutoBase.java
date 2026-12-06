package org.firstinspires.ftc.teamcode.auton;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Helper.GamepadHelper;
import org.firstinspires.ftc.teamcode.Helper.Turret;
import org.firstinspires.ftc.teamcode.Intake;
import org.firstinspires.ftc.teamcode.Shooter;
import org.firstinspires.ftc.teamcode.localizer;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PoseStorage;

import java.util.ArrayList;
import java.util.List;

/**
 * Red auto from the Pedro Pathing Visualizer: launch preloads, garden pickup, second flower,
 * alliance flower, then push the partner and park. 12 paths, about 29 s in the visualizer.
 *
 * Place the robot at the original spot, back on the wall, facing the hive: (55, 9) facing 90 deg (Pedro
 * coordinates), before INIT. It drives 6 in forward and 4 in right (to x 59, in line with the hive) to shoot.
 *
 * This is the shared code, not an OpMode on its own. Several OpModes use it (same start, shooter, intake,
 * lights and settings) and each picks a Routine:
 *   "2.5 Regular"   Auto2_5Regular: 2.5 tips, 4th launch at the SCORE cell from the first launch spot.
 *   "2.5 Failsafe"  Auto2_5Failsafe: 4th launch at the same cell as launches 2-3, from the second launch
 *                   spot, to make up for misses on tip 2. No park (its time went to the back flower).
 *   "2 Tip"         Auto2Tip: stops after the 3rd launch (tip 2), then pushes and parks.
 *   "3 Tip Fallback" Auto3TipFallback: 2.5 Failsafe, but the 4th launch uses the partner's preloads (against
 *                   its top side) instead of the alliance flower: a much shorter trip.
 *
 * The flywheel PID holds Shooter.Vel from START until the last launch. Each launch waits until the flywheel
 * is at speed (at most LAUNCH_SPEED_WAIT_MAX_MS; only the preloads ever wait, the first spot is close to
 * the start), then feeds the balls through (Intake.shoot) for LAUNCH_MS. The intake turns on for the garden
 * and never turns off after that: each launch goes straight back to intaking (like A after Y in TeleOp).
 * The turret is held facing straight forward: the path headings at the launch spots (LAUNCH1/2_HEADING, 90 / 270 deg) aim the robot.
 * The scraper (TeleOp dpad down / dpad up) is up from INIT and for the garden. It only goes down for the
 * flowers: the pollen sits in the bottom of the flower, so the scraper drops on the way there and is already
 * down when the robot drives in, sliding in underneath to scrape the pollen out. The robot backs off with it
 * still down, then it goes back up.
 *
 * "Shooter Tune" (AutoShooterTune) only does the first drive, then stops and stays put (no launch, flywheel off).
 *
 * Both status lights ("leftLED", "rightLED") show the same color, so you can see what the auto is doing:
 *   off = just driving (before the garden only), green = intake running, blue = feeding balls into the shooter,
 *   red = feeding, but the flywheel was under speed when feeding started (that launch was probably short).
 */
public abstract class TipAutoBase extends OpMode {

    // ---------------- Auto settings (shared by all the autos) ----------------
    // These are NOT in Panels: only the shooter (Shooter.Vel / hoodAng) is tuned there.
    // Change them here in the file and run it on the robot again.

    // Drive speed for every path, as a fraction of the robot's top speed (0.5 = half speed, 1 = full speed).
    private static final double DRIVE_SPEED = 1.0;
    // How long the intake + transfer feed balls into the shooter at each launch spot (ms).
    private static final double LAUNCH_MS = 2000;
    // At every launch spot the robot sits still this long before feeding, so it isn't still rolling
    // forward when the balls go (ms).
    private static final double LAUNCH_SETTLE_MS = 500;
    // Before feeding, a launch also waits for the flywheel to be at speed, but never longer than this (ms).
    // It counts at the same time as LAUNCH_SETTLE_MS, so it only adds time if the flywheel is still slow.
    private static final double LAUNCH_SPEED_WAIT_MAX_MS = 1000;
    // How long the robot sits still with the intake running at the end of the garden and alliance flower pickups (ms).
    private static final double INTAKE_WAIT_MS = 800;
    // The same for the back flower (the first flower, its balls are tip 2), which needs longer to get the balls
    // out. It got the time the 2.5 Failsafe's park used to take (ms).
    private static final double BACK_FLOWER_WAIT_MS = 1800;
    // How fast the robot drives into the back flower, as a fraction of full speed (1 = full). Slower so the
    // scraper slides in under the pollen instead of slamming the flower. Full speed again once it's in.
    private static final double BACK_FLOWER_DRIVE_IN_SPEED = 0.4;
    // Wiggle at each flower: once the robot is in, it backs off WIGGLE_IN and pushes back in, a few times, with the
    // scraper down, so the scraper works all the pollen out of the bottom of the flower. Each move takes
    // WIGGLE_STEP_MS, so one back-and-in is 0.5 s. It uses up the intake wait (whatever is left, it holds in).
    private static final double WIGGLE_IN = 3;                // inches back off each time
    private static final double WIGGLE_STEP_MS = 250;
    private static final int BACK_FLOWER_WIGGLES = 3;         // 1.5 s of the back flower's 1.8 s (same total time)
    private static final int ALLIANCE_FLOWER_WIGGLES = 2;     // 1.0 s (was a 0.8 s wait)
    // How close to Shooter.Vel (ticks/sec) the flywheel must be to count as "at speed" (blue vs red light).
    private static final double SPEED_TOLERANCE = 50;

    // Where the garden pickup aims (Pedro inches = the robot's center). The robot drives front-first into the
    // wall by the garden (the start wall, y = 0, square to the shots), scraper up. GARDEN_Y = 10.5 is 3 in past
    // the 13.5 that still missed the last ball (and 6 in past where the scraper touches the wall), so the robot
    // hits the wall hard and keeps pushing into it for the whole garden wait.
    //   Lower GARDEN_Y = further into the wall in front.  Lower GARDEN_X = closer to the side wall.
    private static final double GARDEN_X = 8.5;
    private static final double GARDEN_Y = 10.5;

    // First launch spot (the preloads, the 4th launch in 2.5 Regular, and where "Shooter Tune" stops), as the
    // robot center's y (Pedro inches). The robot starts at y = 9 with its back on the wall, so it drives
    // LAUNCH1_Y - 9 in forward. Closer to the wall shoots more accurately. Was 20.5 (11.5 in forward).
    // Don't go below 15: the second launch spot moves with it and its back would get within 2 in of the top flower.
    private static final double LAUNCH1_Y = 15;
    // Second launch spot (launches 2-3, and the 4th in 2.5 Failsafe): the mirror image of the first spot across
    // the middle of the hive (y 70.75), facing 270 instead of 90, so both spots are the same shot (same distance,
    // straight at the cell) and the same Shooter.Vel / hoodAng work for both. The visualizer pair was 20.5 / 121.
    // LAUNCH1_Y = 15 -> LAUNCH2_Y = 126.5: the robot's back is then about 2 in below the top flower's tip.
    private static final double LAUNCH2_Y = 141.5 - LAUNCH1_Y;
    // Where the robot STARTS: the original spot, x 55, back on the start wall, facing 90 (START_X).
    // Both launch spots are 4 in right of that, at x 59: the middle of the 3rd tile from the left wall (2.5 tiles of
    // 23.6 in), directly in line with the middle of the hive's red cells, so the shots go straight at the hive.
    // The first drive goes 6 in forward and 4 in right before the preloads are shot.
    private static final double START_X = 55;
    private static final double LAUNCH_X = 59;
    // Aim at the launch spots (degrees): straight at the hive. The second spot is the mirror image (270).
    // Shots left: lower LAUNCH1_HEADING. Right: raise it. Each degree is about 0.6 in at the cell.
    private static final double LAUNCH1_HEADING = 90;
    // Second launch spot only (launches 2-3, the tip 2 shots, and the 4th launch in the fallbacks): at x 59 the
    // robot ended up over the mid line there, after the long drives to it. So it sits 3 in further from the line,
    // at x 56 (its side is then about 6 in from the line), and turns 4 deg toward the cell (274 instead of 270)
    // so the shot still goes at the middle of the cell. Shots left/right there: change LAUNCH2_HEADING.
    private static final double LAUNCH2_X = 56;
    private static final double LAUNCH2_HEADING = 274;

    // Scraper at the flowers (second flower and alliance flower).
    // It drops (with the intake on, like dpad down) on the way to the spot in front of the flower, once the
    // robot is this close to that spot (inches), so it's down before the robot drives in. The second flower's
    // spot is only 10.5 in from the second launch spot, so there it drops as soon as the robot leaves.
    private static final double SCRAPER_DOWN_IN = 12;
    // After the wait at the flower the robot backs off with the scraper still down (lifting it while it's
    // under the flower would hit the flower). It goes up once the robot is this far back (inches).
    private static final double SCRAPER_UP_IN = 6;
    // Before driving into a flower the robot squares up in front of it: it holds the spot until it faces the
    // flower within SQUARE_UP_DEG, so it drives in straight. Never longer than SQUARE_UP_MAX_MS. This matters for
    // the back flower, where the robot spins about 175 deg on the short way there from the launch spot.
    private static final double SQUARE_UP_DEG = 3;
    private static final double SQUARE_UP_MAX_MS = 500;
    // Squaring up also waits until the robot is centered on the flower, within this many inches sideways, so the
    // scraper goes in the middle of the flower.
    private static final double CENTER_TOLERANCE_IN = 0.5;
    // Alliance flower center, y in Pedro inches: it spans y 43.65-50.35 in the visualizer field (was 47.2).
    private static final double ALLIANCE_FLOWER_Y = 47.0;
    // The robot doesn't drive into a flower until the scraper has had this long to get all the way down since
    // it was told to drop (ms). It usually drops well before the robot gets there, so this rarely adds time.
    private static final double SCRAPER_DOWN_SETTLE_MS = 600;
    // Back (second) flower center, x in Pedro inches (see the poses below)
    private static final double BACK_FLOWER_X = 46.75;

    // Driving into the garden wall or a flower: once the robot has been almost still (under STALL_SPEED in/s)
    // for STALL_MS, it has hit it, so it stops pushing and holds right there for the pickup.
    private static final double STALL_SPEED = 2;
    private static final double STALL_MS = 250;

    // Light colors (goBILDA RGB light position 0-1). Tweak here if a color looks wrong on the robot.
    private static final double LIGHT_INTAKE = 0.500;      // green
    private static final double LIGHT_SHOOT = 0.611;       // blue
    private static final double LIGHT_SHOOT_SLOW = 0.277;  // red
    private static final double LIGHT_OFF = 0.0;           // off

    private enum Lights { OFF, INTAKE, SHOOT, SHOOT_SLOW }
    private Lights lights = Lights.OFF;
    private ServoImplEx leftLight, rightLight; // null if they aren't in the robot config

    private Follower follower;
    private Intake intake;
    private Shooter shooter;
    private Turret turret;
    private List<VoltageSensor> voltageSensors;

    private final ElapsedTime autoTimer = new ElapsedTime();
    private String currentStep = "Waiting for START";
    private final List<String> timeline = new ArrayList<>(); // "Launch 1 0.9", "Back flower 12.9", ... (seconds)
    private int launchCount = 0;
    private Pose flowerStop; // where the robot actually stopped at the last flower (scraper goes up SCRAPER_UP_IN from here)
    private Pose wiggleBase; // where the robot hit the flower, the wiggle backs off from here
    private final ElapsedTime pushTimer = new ElapsedTime();  // time since the current driveInto path started
    private final ElapsedTime stillTimer = new ElapsedTime(); // time the robot has been almost still
    private final ElapsedTime scraperDownTimer = new ElapsedTime(); // time since the scraper was told to drop
    private boolean scraperIsDown = false;

    // =====================================================================================
    // Poses and paths: pasted from the Pedro Pathing Visualizer export.
    // If you change the auto in the visualizer, paste the new export over this section.
    // =====================================================================================

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Field size in Pedro inches (the visualizer field: walls at 0 and 141.5)
    private static final double FIELD = 141.5;

    /**
     * Every pose below is written for RED. For BLUE (localizer.RED_ALLIANCE = false) the same auto is turned 180 deg around the middle
     * of the field: the blue side of this field is the red side turned around (blue drivers on the far wall, blue
     * flowers / loading zone / garden in the opposite corners), so x -> 141.5 - x, y -> 141.5 - y, heading + 180.
     * Turning keeps every turn going the same way, so all the red clearances still hold.
     */
    private Pose fieldPose(double x, double y, double headingDeg) {
        if (!blue()) return poseFactory.of(x, y, headingDeg);
        return poseFactory.of(FIELD - x, FIELD - y, headingDeg + 180);
    }

    // Start: the original spot (START_X = 55), back on the wall (y 9), facing 90. The first launch spot is 4 in right.
    private final Pose start = fieldPose(START_X, 9, 90);
    // The first launch spot is (LAUNCH_X, LAUNCH1_Y) (settings above). The visualizer export had (55, 20.5).
    // LAUNCH1_HEADING (90, straight at the hive) aims the preloads.
    private final Pose preloadlaunch = fieldPose(LAUNCH_X, LAUNCH1_Y, LAUNCH1_HEADING);
    // The garden pickup ends at (GARDEN_X, GARDEN_Y) (settings above). The visualizer export had (8.5, 11).
    private final Pose gardenpickup = fieldPose(GARDEN_X, GARDEN_Y, -90);
    private final Pose gardenpickupControl1 = fieldPose(30, 21, 0);
    private final Pose gardenpickupControl2 = fieldPose(GARDEN_X, 26, 0);
    // 85, not the launch heading 90: 90 to 270 is exactly half a turn, so Pedro could turn either way.
    // 85 keeps the turn clockwise (through 0) like before; the robot starts it 5 deg ahead, which is fine.
    private final Pose gardenpickupSegment1Start = fieldPose(GARDEN_X, GARDEN_Y, 85);
    private final Pose gardenpickupSegment1End = fieldPose(GARDEN_X, GARDEN_Y, 270);
    private final Pose gardenpickupSegment2Heading = fieldPose(GARDEN_X, GARDEN_Y, 270);
    private final Pose gardentosecondlaunchStart = fieldPose(GARDEN_X, GARDEN_Y, 270);
    // Second launch spot: (LAUNCH2_X, LAUNCH2_Y) facing LAUNCH2_HEADING (settings above). The visualizer had (55, 121) facing 275.
    private final Pose gardentosecondlaunch = fieldPose(LAUNCH2_X, LAUNCH2_Y, LAUNCH2_HEADING);
    // Control points moved away from the hive (was 36,32 / 46,69 / 9,109): ~8 in of clearance instead of ~3
    private final Pose gardentosecondlaunchControl1 = fieldPose(34, 34, 0);
    private final Pose gardentosecondlaunchControl2 = fieldPose(42, 78, 0);
    private final Pose gardentosecondlaunchControl3 = fieldPose(5, 123, 0);
    // 275, not the launch heading 270: 270 to 90 is exactly half a turn, so Pedro could turn either way.
    // 275 keeps the turn counterclockwise (through 0) like before; the robot starts it 5 deg behind, which is fine.
    private final Pose tosecondflowerStart = fieldPose(LAUNCH2_X, LAUNCH2_Y, 275);
    // Back (second) flower: x = 46.75 is the flower's center in the visualizer field (it spans x 43.4-50.1).
    // The visualizer export had 47.2, about half an inch off.
    private final Pose tosecondflower = fieldPose(BACK_FLOWER_X, 114, 90);
    // Flower stops, further into the flower than the visualizer's (47.2, 121.5) / (20, 47.2), so the scraper
    // gets all the way in. Alliance flower: 3 in further (x 17); if the robot hits the flower first it holds there.
    // Back flower: 6 in further (y 127.5, was 124.5, which didn't push in enough), and the robot keeps pushing
    // into it for the whole intake wait instead of holding where it hit (see intoFlower).
    private final Pose intakesecondflower = fieldPose(BACK_FLOWER_X, 127.5, 90);
    private final Pose backoffsecondflower = fieldPose(BACK_FLOWER_X, 114, 90);
    private final Pose backtosecondlaunchStart = fieldPose(BACK_FLOWER_X, 114, 90);
    private final Pose backtosecondlaunch = fieldPose(LAUNCH2_X, LAUNCH2_Y, LAUNCH2_HEADING);
    // The turn back to the launch spot goes 90 -> 275 clockwise like before, then the last bit 275 -> 270
    // (90 -> 270 directly is exactly half a turn, either way).
    private final Pose backtosecondlaunchTurn = fieldPose(LAUNCH2_X, LAUNCH2_Y, 275);
    private final Pose toallianceflower = fieldPose(28, ALLIANCE_FLOWER_Y, 180);
    // Control points moved away from the hive (was 8,109 / 47,89 / 26,58): ~8 in of clearance instead of ~5
    private final Pose toallianceflowerControl1 = fieldPose(1, 115, 0);
    private final Pose toallianceflowerControl2 = fieldPose(50, 85, 0);
    private final Pose toallianceflowerControl3 = fieldPose(19, 53, 0);
    private final Pose toallianceflowerSegment1Heading = fieldPose(28, ALLIANCE_FLOWER_Y, 270);
    private final Pose toallianceflowerSegment2Start = fieldPose(28, ALLIANCE_FLOWER_Y, 270);
    private final Pose toallianceflowerSegment2End = fieldPose(28, ALLIANCE_FLOWER_Y, 180);
    private final Pose intakeallianceflower = fieldPose(17, ALLIANCE_FLOWER_Y, 180);
    private final Pose backtofirstlaunchStart = fieldPose(17, ALLIANCE_FLOWER_Y, 180);
    private final Pose backtofirstlaunch = fieldPose(LAUNCH_X, LAUNCH1_Y, LAUNCH1_HEADING); // same spot and aim as the preloads
    private final Pose backtofirstlaunchControl1 = fieldPose(30, ALLIANCE_FLOWER_Y, 0);
    private final Pose backtofirstlaunchControl2 = fieldPose(36, LAUNCH1_Y, 0);
    private final Pose topushline = fieldPose(11, 65, -90);
    // Control points moved away from the hive corner (was 34,34 / 22,66): ~9 in of clearance instead of ~5
    private final Pose topushlineControl1 = fieldPose(31, 28, 0);
    private final Pose topushlineControl2 = fieldPose(20, 63, 0);
    private final Pose topushlineSegment1Start = fieldPose(11, 65, 85); // 85 for a clockwise turn, like the garden
    private final Pose topushlineSegment1End = fieldPose(11, 65, 270);
    private final Pose topushlineSegment2Heading = fieldPose(11, 65, 270);
    private final Pose pushpartnerandpark = fieldPose(11, 92, 270);

    // "2 Tip" only (Auto2Tip): from the second launch spot down the hive's left side, then
    // across under the partner to the push line. About 4.5 in from the hive and 3 in from the partner
    // (18 in robot, partner where the visualizer save puts it). Not part of the visualizer export.
    private final Pose hivesidelow = fieldPose(30, 62, 270);
    private final Pose secondlaunchtohivesideControl1 = fieldPose(30, 124, 0);
    private final Pose secondlaunchtohivesideControl2 = fieldPose(30, 110, 0);

    // "2.5 Failsafe" only (Auto2_5Failsafe): back off the alliance flower, then the "to alliance flower"
    // curve run backwards to the second launch spot, turning to 270 while still near the flower.
    // Same hive / partner clearance as that curve (about 6.5 in / 1 in for an 18 in robot).
    private final Pose backoffallianceflower = fieldPose(28, ALLIANCE_FLOWER_Y, 180);

    // "3 Tip Fallback" only (Auto3TipFallback): instead of the alliance flower, the partner's 4 preloads.
    // The partner robot is assumed against the left wall at x 0-18, y 76-94 (just below the loading zone), and its
    // 4 preloads sit in a row against its TOP side (the side toward the loading zone and our launch spot), starting
    // at the wall: about x 0-12, y 94-97. From the second launch spot our robot drives straight over, facing 270
    // (no turning), with its left side on the wall (x 9) so the intake covers the ball in the corner. It drives down
    // into the balls (scraper up, like the garden), stops pushing as soon as it hits them (no partner push), backs
    // up and drives straight back to the second launch spot for the 4th launch. About 17 in from the hive.
    private final Pose partnerballsLineUp = fieldPose(9, 118, 270);    // scraper tip 6.5 in above the balls
    private final Pose partnerballsIn = fieldPose(9, 109.5, 270);      // 2 in past touching (111.5): it holds on the hit
    private final Pose partnerballsControl = fieldPose(30, 122, 0);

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
        return Paths.line(backtosecondlaunchStart, backtosecondlaunch).heading(Interpolator.piecewise().until(0.8, Interpolator.linear(backtosecondlaunchStart, backtosecondlaunchTurn)).until(1, Interpolator.linear(backtosecondlaunchTurn, backtosecondlaunch)));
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

    /** "3 Tip Fallback": second launch spot -> above the partner's balls, still facing 270 (no turning). */
    public Path topartnerballs() {
        return Paths.curve(backtosecondlaunch, partnerballsControl, partnerballsLineUp).constant(partnerballsLineUp);
    }

    /** "3 Tip Fallback": straight down into the balls against the partner's top side. */
    public Path intopartnerballs() {
        return Paths.line(partnerballsLineUp, partnerballsIn).constant(partnerballsIn);
    }

    /** "3 Tip Fallback": straight back up off the balls / partner. */
    public Path backoutfrompartner() {
        return Paths.line(partnerballsIn, partnerballsLineUp).constant(partnerballsLineUp);
    }

    /** "3 Tip Fallback": straight back to the second launch spot, still facing 270. */
    public Path partnertosecondlaunch() {
        // Keeps facing 270 until it is off the wall (half way), then turns the last 4 deg to LAUNCH2_HEADING
        return Paths.curve(partnerballsLineUp, partnerballsControl, backtosecondlaunch)
                .heading(Interpolator.piecewise().until(0.5, Interpolator.constant(partnerballsLineUp))
                        .until(1, Interpolator.linear(partnerballsLineUp, backtosecondlaunch)));
    }

    // "Top Corner" only (AutoTopCorner): starts in the top-left corner (red; blue is turned around like every
    // pose): back on the top wall, side on the left wall, facing down at the hive. 16 in wide x 18 in long robot,
    // so its center is 8 in off the side wall and 9 in off the top wall. Not in the loading zone (that stops at
    // y 119.2, the robot starts at 123.5 and up). It drops down off the top wall first, so it passes about 2.6 in
    // under the top flower, to the normal second launch spot. After the shot it parks partly in the loading zone
    // (x 0-11.3, y 95-119 on the left wall): robot x 4-20, about 4 in off the left wall.
    private final Pose topcornerstart = fieldPose(8, 132.5, 270);
    private final Pose topcornerControl = fieldPose(24, 122, 0);
    private final Pose topcornerpark = fieldPose(12, 112, 270);

    /** "Top Corner": from the corner to the second launch spot (270 -> LAUNCH2_HEADING). */
    public Path topcornertolaunch() {
        return Paths.curve(topcornerstart, topcornerControl, backtosecondlaunch).linear(topcornerstart, backtosecondlaunch);
    }

    /** "Top Corner": from the second launch spot to the park in the loading zone, facing 270. */
    public Path secondlaunchtopark() {
        return Paths.line(backtosecondlaunch, topcornerpark)
                .heading(Interpolator.piecewise().until(0.5, Interpolator.linear(backtosecondlaunch, topcornerpark))
                        .until(1, Interpolator.constant(topcornerpark)));
    }

    // =====================================================================================
    // The auto routine: paths in visualizer order, with the mechanism actions between them.
    // =====================================================================================

    /** The three versions of this auto. Each OpMode class picks one by overriding routine(). */
    protected enum Routine {
        /** "2.5 Regular": 4th launch from the first launch spot at the SCORE cell (half of a third tip). */
        TWO_AND_A_HALF_TIPS,
        /** "2 Tip": stop scoring after the 3rd launch (tip 2), then push the partner and park. */
        TWO_TIPS,
        /** "2.5 Failsafe": 4th launch from the second launch spot at the SAME cell as launches 2-3,
         *  so it makes up for any balls that missed tip 2. If tip 2 already happened, those 4 are spare.
         *  No park: that time goes to the back flower (BACK_FLOWER_WAIT_MS). */
        FAILSAFE,
        /** "3 Tip Fallback": the same as 2.5 Failsafe, but the 4th launch's balls are the partner's preloads
         *  (against the partner's top side) instead of the alliance flower. Much shorter trip, no turning. */
        PARTNER_FALLBACK,
        /** "Shooter Tune": only the first drive (to the first launch spot, LAUNCH1_Y), then it stops and stays put. */
        SHOOTER_TUNE,
        /** "Top Corner": starts in the top-left corner, drives to the second launch spot, waits for the partner's
         *  tip (TOP_CORNER_SHOOT_AT_S), shoots its preloads at the cell that is up after that tip, then parks in
         *  the loading zone. */
        TOP_CORNER
    }

    // "Shooter Tune": how long the robot holds the end spot to settle before the drive motors turn off (ms)
    private static final double TUNE_SETTLE_MS = 500;
    // "Top Corner": the shot doesn't start before this many seconds into auto, so the partner's preload tip has
    // happened and the cell this spot aims at is the one that's up. Shot ~2.5 s, park ~2 s after that.
    private static final double TOP_CORNER_SHOOT_AT_S = 6;

    /** Which version this OpMode runs. */
    protected abstract Routine routine();

    /** Where this auto starts: the top-left corner for "Top Corner", the original spot for every other one. */
    private Pose startPose() {
        return routine() == Routine.TOP_CORNER ? topcornerstart : start;
    }

    /**
     * The alliance comes from localizer.RED_ALLIANCE, the same constant TeleOp uses (turret target, field-centric
     * forward, Fallbacks corners), so changing it in localizer.java switches everything. Read when INIT is pressed.
     * false = red (the poses as written), true = blue (the same auto turned 180 deg around the field center).
     */
    protected boolean blue() {
        return !localizer.RED_ALLIANCE;
    }

    private Command autoRoutine() {
        switch (routine()) {
            case SHOOTER_TUNE:
                // Only the first drive of the real autos, to the preload launch spot. No launch, flywheel off.
                return sequential(
                        drive("Forward to launch spot", preloadlaunch()),
                        // Pause: hold the exact end spot for a moment so the robot settles there...
                        instant(() -> currentStep = "Settling"),
                        waitMs(TUNE_SETTLE_MS),
                        // ...then drive motors off with the brakes on: no more movement until the auto ends
                        instant(() -> {
                            follower.stop();
                            currentStep = "Stopped at launch spot. Switch to TeleOp to tune";
                        })
                );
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
                        leaveFlower("Back off alliance flower", backoffallianceflower()),
                        drive("Alliance flower to second launch", allianceflowertosecondlaunch()),
                        launch(),
                        // No park: the robot stays at the second launch spot (its time went to the back flower)
                        instant(() -> shooter.runFlywheel = false),
                        done()
                );
            case TOP_CORNER:
                return sequential(
                        mark("To launch"),
                        drive("Corner to second launch spot", topcornertolaunch()),
                        instant(() -> currentStep = String.format("Waiting for the tip (shoots at %.0f s)", TOP_CORNER_SHOOT_AT_S)),
                        waitUntil(() -> autoTimer.seconds() >= TOP_CORNER_SHOOT_AT_S),
                        launch(),
                        instant(() -> shooter.runFlywheel = false),
                        mark("Park"),
                        drive("Park in the loading zone", secondlaunchtopark()),
                        done()
                );
            case PARTNER_FALLBACK:
                return sequential(
                        tipsOneAndTwo(),
                        // Partner's preloads instead of the alliance flower (intake is still on from launch 3,
                        // scraper stays up like the garden). Drive into them and hold there (no partner push).
                        mark("Partner balls"),
                        drive("To partner's balls", topartnerballs()),
                        driveInto("Into partner's balls", intopartnerballs(), true),
                        waitMs(INTAKE_WAIT_MS),
                        drive("Back off partner's balls", backoutfrompartner()),
                        // 4th launch from the second launch spot, the same cell as launches 2-3
                        drive("Partner to second launch", partnertosecondlaunch()),
                        launch(),
                        instant(() -> shooter.runFlywheel = false),
                        done()
                );
            default:
                return sequential(
                        tipsOneAndTwo(),
                        allianceFlower(),
                        // 4th launch from the first launch spot, at the SCORE cell
                        leaveFlower("Back to first launch", backtofirstlaunch()),
                        launch(),

                        // Scoring done: spin down, push the partner and park
                        instant(() -> shooter.runFlywheel = false),
                        mark("Park"),
                        drive("To push line", topushline()),
                        drive("Push partner and park", pushpartnerandpark()),
                        done()
                );
        }
    }

    /** Alliance flower pickup (2.5 and failsafe). The routine then leaves with leaveFlower(). */
    private Command allianceFlower() {
        return sequential(
                mark("Alliance flower"),
                toFlower("To alliance flower", toallianceflower(), toallianceflower),
                intoFlower("Intake alliance flower", intakeallianceflower(), false, INTAKE_WAIT_MS, 1.0,
                        ALLIANCE_FLOWER_WIGGLES, intakeallianceflower)
        );
    }

    /** From the second launch spot (2-tip and failsafe): spin down, down the hive's left side, push the partner and park. */
    private Command parkFromSecondLaunch() {
        return sequential(
                instant(() -> shooter.runFlywheel = false),
                mark("Park"),
                drive("Down the hive's left side", secondlaunchtohiveside()),
                drive("Across to push line", hivesidetopushline()),
                drive("Push partner and park", pushpartnerandpark()),
                done()
        );
    }

    /** Steps 1-4, the same in both autos: preload launch, garden, second flower. Ends at the second launch spot. */
    private Command tipsOneAndTwo() {
        return sequential(
                // 1. Launch the preloads
                drive("Preload launch", preloadlaunch()),
                launch(),

                // 2. Sweep the garden with the intake running (scraper stays up): hit the wall and keep pushing
                //    into it for the whole wait, so the intake gets the last ball against the wall
                intakeOn(),
                mark("Garden"),
                driveInto("Garden pickup", gardenpickup(), false),
                waitMs(INTAKE_WAIT_MS),

                // 3. Long curve up to the second launch spot
                drive("Garden to second launch", gardentosecondlaunch()),
                launch(),

                // 4. Second flower: scraper down on the way, drive in, back off, launch again
                mark("Back flower"),
                toFlower("To second flower", tosecondflower(), tosecondflower),
                intoFlower("Intake second flower", intakesecondflower(), true, BACK_FLOWER_WAIT_MS,
                        BACK_FLOWER_DRIVE_IN_SPEED, BACK_FLOWER_WIGGLES, intakesecondflower), // slow in, wiggles, pushes in
                leaveFlower("Back off second flower", backoffsecondflower()),
                drive("Back to second launch", backtosecondlaunch()),
                launch()
        );
    }

    /** Adds "label time" to the timeline shown on the Driver Hub, so a run shows where the 30 s go. */
    private Command mark(String label) {
        return instant(() -> timeline.add(String.format("%s %.1f", label, autoTimer.seconds())));
    }

    /** The end of a routine: "Done" on telemetry and in the timeline. */
    private Command done() {
        return sequential(instant(() -> currentStep = "Done"), mark("Done"));
    }

    /** Follows one path and shows its name on telemetry while it runs. */
    private Command drive(String name, Path path) {
        return sequential(
                instant(() -> currentStep = name),
                follow(follower, path)
        );
    }

    /**
     * Sits still for LAUNCH_SETTLE_MS (and until the flywheel is at speed, at most LAUNCH_SPEED_WAIT_MAX_MS),
     * then feeds the balls for LAUNCH_MS, then goes straight back to intaking (transfer off). The intake is never
     * turned off in the auto: nothing in it stops the intake (TeleOp's auto-stops only run in Intake.updateIntake).
     */
    private Command launch() {
        return sequential(
                instant(() -> {
                    currentStep = "Launching (settling, waiting for flywheel speed)";
                    launchCount++;
                    timeline.add(String.format("Launch %d %.1f", launchCount, autoTimer.seconds()));
                }),
                parallel(
                        waitMs(LAUNCH_SETTLE_MS),
                        race(waitUntil(this::flywheelAtSpeed), waitMs(LAUNCH_SPEED_WAIT_MAX_MS))
                ),
                instant(() -> {
                    currentStep = "Launching";
                    // Red instead of blue if the flywheel was under speed when feeding started
                    lights = flywheelAtSpeed() ? Lights.SHOOT : Lights.SHOOT_SLOW;
                    intake.shoot();
                }),
                waitMs(LAUNCH_MS),
                instant(() -> {
                    intake.intake(); // keep the intake on for the rest of the auto
                    lights = Lights.INTAKE;
                })
        );
    }

    /** Intake rollers on (transfer off), the same as A in TeleOp. The scraper isn't touched. */
    private Command intakeOn() {
        return instant(() -> {
            intake.intake();
            lights = Lights.INTAKE;
        });
    }

    // ---------------- Flowers: the pollen is at the bottom, so the scraper is down BEFORE the robot gets there ----------------

    /**
     * Drives to the spot in front of a flower (lineUpSpot = the end of lineUp). Once the robot is within
     * SCRAPER_DOWN_IN of that spot, the scraper goes down and the intake turns on (dpad down in TeleOp).
     * Then, before it drives in, both of these at once:
     *   - square up: hold the spot until it faces the flower (SQUARE_UP_DEG, at most SQUARE_UP_MAX_MS)
     *   - wait until the scraper is all the way down (SCRAPER_DOWN_SETTLE_MS since it was told to drop)
     */
    private Command toFlower(String name, Path lineUp, Pose lineUpSpot) {
        return sequential(
                deadline(
                        drive(name, lineUp),
                        sequential(waitUntil(() -> distanceTo(lineUpSpot) < SCRAPER_DOWN_IN), scraperDownIntakeOn())
                ),
                scraperDownIntakeOn(), // in case the robot never read as that close (does nothing if already down)
                instant(() -> currentStep = name + " (squaring up, scraper going down)"),
                parallel(
                        race(waitUntil(() -> facing(lineUpSpot) && centeredOn(lineUpSpot)), waitMs(SQUARE_UP_MAX_MS)),
                        waitUntil(() -> scraperDownTimer.milliseconds() >= SCRAPER_DOWN_SETTLE_MS)
                )
        );
    }

    /** True when the robot's heading is within SQUARE_UP_DEG of the pose's heading. */
    private boolean facing(Pose pose) {
        double error = Math.toDegrees(follower.pose().heading() - pose.heading());
        error = ((error % 360) + 540) % 360 - 180; // wrap to -180..180
        return Math.abs(error) < SQUARE_UP_DEG;
    }

    /**
     * True when the robot (and so the scraper) is within CENTER_TOLERANCE_IN, sideways, of the line the pose faces
     * along: the line straight into the middle of the flower.
     */
    private boolean centeredOn(Pose pose) {
        Pose robot = follower.pose();
        double h = pose.heading();
        double sideways = (robot.x() - pose.x()) * Math.sin(h) - (robot.y() - pose.y()) * Math.cos(h);
        return Math.abs(sideways) < CENTER_TOLERANCE_IN;
    }

    /**
     * Drives into the flower with the scraper already down so it slides in under the pollen, wiggles (backs off
     * WIGGLE_IN and pushes back in to deepTarget, `wiggles` times), then holds in for whatever is left of waitMs,
     * all with the intake running. keepPushing = true: once it hits the flower it keeps driving into it (back
     * flower); false: it holds where it hit until the wiggle starts (alliance flower).
     * driveInSpeed: top speed for the drive in (fraction of full speed, 1 = full); back to full for the wiggle.
     */
    private Command intoFlower(String name, Path driveIn, boolean keepPushing, double waitMs, double driveInSpeed,
                               int wiggles, Pose deepTarget) {
        return sequential(
                instant(() -> setPathSpeed(driveInSpeed)),
                driveInto(name, driveIn, !keepPushing),
                instant(this::applyDriveSpeed),
                wiggle(name, deepTarget, wiggles),
                waitMs(Math.max(0, waitMs - wiggles * 2 * WIGGLE_STEP_MS)),
                instant(() -> flowerStop = follower.pose())
        );
    }

    /**
     * At a flower, scraper down: back off WIGGLE_IN from where the robot hit the flower, then push back in toward
     * deepTarget (past the flower, so it pushes in hard), `times` times, WIGGLE_STEP_MS per move.
     */
    private Command wiggle(String name, Pose deepTarget, int times) {
        if (times <= 0) return instant(() -> { });
        Command[] steps = new Command[1 + 2 * times];
        steps[0] = instant(() -> {
            wiggleBase = follower.pose();
            currentStep = name + " (wiggling)";
        });
        for (int i = 0; i < times; i++) {
            steps[1 + 2 * i] = sequential(instant(() -> follower.hold(wiggleBackPose())), waitMs(WIGGLE_STEP_MS));
            steps[2 + 2 * i] = sequential(instant(() -> follower.hold(deepTarget)), waitMs(WIGGLE_STEP_MS));
        }
        return sequential(steps);
    }

    /** WIGGLE_IN straight back from where the robot hit the flower (opposite the way it's facing). */
    private Pose wiggleBackPose() {
        double h = wiggleBase.heading();
        return poseFactory.of(wiggleBase.x() - WIGGLE_IN * Math.cos(h), wiggleBase.y() - WIGGLE_IN * Math.sin(h),
                Math.toDegrees(h));
    }

    /**
     * Follows a path that ends pushed into a wall or a flower (the garden and the flowers aim a few inches past
     * it). If the robot stops moving before the end of the path, it has hit it, and this step ends so the auto
     * carries on. holdWhenHit = true: it holds right there (stops pushing). false: it keeps pushing toward the
     * end of the path until the next path starts (the step after this is always a short wait).
     */
    private Command driveInto(String name, Path path, boolean holdWhenHit) {
        return race(
                drive(name, path),
                sequential(
                        instant(() -> {
                            pushTimer.reset();
                            stillTimer.reset();
                        }),
                        waitUntil(this::stoppedAgainstSomething),
                        instant(() -> {
                            if (holdWhenHit) {
                                follower.hold(follower.pose());
                                currentStep = name + " (hit it, holding)";
                            } else {
                                currentStep = name + " (hit it, still pushing in)";
                            }
                        })
                )
        );
    }

    /** True once the robot has been almost still for STALL_MS, at least 0.5 s after the path started. */
    private boolean stoppedAgainstSomething() {
        if (follower.velocity().linSpeed() > STALL_SPEED) stillTimer.reset();
        return pushTimer.milliseconds() > 500 && stillTimer.milliseconds() > STALL_MS;
    }

    /**
     * Leaves the flower with the scraper still down; it goes up (dpad up) once the robot is SCRAPER_UP_IN from
     * where it stopped at the flower. The intake keeps running until the next launch.
     */
    private Command leaveFlower(String name, Path away) {
        return sequential(
                deadline(
                        drive(name, away),
                        sequential(waitUntil(() -> flowerStop == null || distanceTo(flowerStop) > SCRAPER_UP_IN),
                                raiseScraper())
                ),
                raiseScraper() // in case the path ended first
        );
    }

    /** Scraper down + intake on (dpad down in TeleOp). Starts the scraper's settle timer only when it was up. */
    private Command scraperDownIntakeOn() {
        return instant(() -> {
            if (!scraperIsDown) {
                intake.scraperDown();
                scraperDownTimer.reset();
                scraperIsDown = true;
            }
            intake.intake();
            lights = Lights.INTAKE;
        });
    }

    private Command raiseScraper() {
        return instant(() -> {
            intake.scraperUp();
            scraperIsDown = false;
        });
    }

    /** Straight-line distance (inches) from the robot to a pose. */
    private double distanceTo(Pose pose) {
        Pose robot = follower.pose();
        return Math.hypot(robot.x() - pose.x(), robot.y() - pose.y());
    }

    /** Both lights show the same color. */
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

    /** Back to the normal speed for every path (DRIVE_SPEED). */
    private void applyDriveSpeed() {
        setPathSpeed(DRIVE_SPEED);
    }

    /** Pedro's maxPathSpeed = fraction of top speed, read live. 1 or more means no limit (Pedro's default). */
    private void setPathSpeed(double fraction) {
        double limit = fraction >= 1.0 ? Double.POSITIVE_INFINITY : Range.clip(fraction, 0.1, 1.0);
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
        follower.setPose(startPose());
        follower.update();

        // The subsystems take a GamepadHelper, but Auto never calls its update(), so no button ever fires.
        GamepadHelper xbox = new GamepadHelper(this);
        intake = new Intake(this, xbox);
        intake.scraperUp(); // same as TeleOp: the scraper starts up (moves as soon as INIT is pressed)
        shooter = new Shooter(this, xbox);
        shooter.inAuto = true; // auto drop boost (Shooter.AUTO_DROP_BOOST); TeleOp keeps DROP_BOOST
        // The robot's heading aims the shots, so hold the turret straight forward (it moves there at INIT)
        turret = new Turret(this);
        turret.aimAt(0);
        turret.update();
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
        turret.update();
        Pose pose = follower.pose();
        Pose s = startPose();
        telemetry.addData("Place robot at", "%s: %s (x %.1f  y %.1f  heading %.0f)",
                blue() ? "BLUE" : "RED",
                routine() == Routine.TOP_CORNER
                        ? "the corner on the far wall, back on that wall, side on the side wall, facing the hive"
                        : "the original spot, back on the wall, facing the hive",
                s.x(), s.y(), Math.toDegrees(s.heading()));
        telemetry.addData("Robot reads", "x %.1f  y %.1f  heading %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }

    @Override
    public void start() {
        applyDriveSpeed();
        autoTimer.reset();
        // PID holds Shooter.Vel from here until after the last launch. "Shooter Tune" doesn't launch: flywheel off.
        shooter.runFlywheel = routine() != Routine.SHOOTER_TUNE;
        Scheduler.schedule(autoRoutine());
    }

    @Override
    public void loop() {
        // Follower first, then the commands that read it
        follower.update();
        turret.update(); // keeps the turret held straight forward
        Scheduler.execute();
        showLights();

        Pose pose = follower.pose();
        PoseStorage.save(pose);

        telemetry.addData("Step", currentStep);
        telemetry.addData("Lights", lights);
        telemetry.addData("Drive speed", DRIVE_SPEED >= 1.0 ? "full" : String.format("%.0f%%", 100 * Range.clip(DRIVE_SPEED, 0.1, 1.0)));
        telemetry.addData("Time", "%.1f s", autoTimer.seconds());
        // When each step started (s). Stays on the Driver Hub after the auto ends: no "Done" = it ran out of time.
        telemetry.addData("Timeline", timeline.isEmpty() ? "-" : String.join("  |  ", timeline));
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
