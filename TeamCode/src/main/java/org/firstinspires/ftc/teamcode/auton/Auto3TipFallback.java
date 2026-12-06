package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "3 Tip Fallback" (red), to try: the same as 2.5 Failsafe through tip 2 (launches 1-3: preloads, garden, back
 * flower), but the 4th launch's balls are the PARTNER's 4 preloads instead of the alliance flower's.
 *
 * Setup: the partner robot against the left wall, just below the red loading zone (Pedro x 0-18, y 76-94).
 * Its 4 preloads in a row against its TOP side (the side toward the loading zone), starting at the wall:
 * about x 0-12, touching the partner. Our robot drives down along the wall into them.
 *
 * After launch 3 our robot drives straight from the second launch spot to above those balls, still facing 270
 * (no turning), drives down into them with the intake on (scraper up, like the garden), holds there for the
 * intake wait (no partner push), backs up and drives straight back to fire them from the second launch spot,
 * at the same cell as launches 2-3. No park. About 2.4 s shorter than 2.5 Failsafe.
 *
 * It is a complete auto: everything comes from TipAutoBase. Start at the original spot, (55, 9) facing 90. Red or blue: localizer.RED_ALLIANCE.
 */
@Autonomous(name = "3 Tip Fallback", group = "Pedro", preselectTeleOp = "Main")
public class Auto3TipFallback extends TipAutoBase {

    @Override
    protected Routine routine() {
        return Routine.PARTNER_FALLBACK;
    }
}
