package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "2.5 Failsafe" (red): the same as 2.5 Regular through tip 2 (launches 1-3) and the alliance flower pickup,
 * but the 4th launch goes back to the SECOND launch spot and fires at the same cell as launches 2-3.
 * If some of those 8 balls missed, these 4 make up the tip. If tip 2 already happened, they are spare.
 * No park after that: its time went to the back flower (BACK_FLOWER_WAIT_MS), so the robot ends at that spot.
 *
 * It is a complete auto: the shooter (PID holding Shooter.Vel), intake, status lights, telemetry and the
 * settings all come from TipAutoBase. Start at the original spot, (55, 9) facing 90. Red or blue: localizer.RED_ALLIANCE.
 */
@Autonomous(name = "2.5 Failsafe", group = "Pedro", preselectTeleOp = "Main")
public class Auto2_5Failsafe extends TipAutoBase {

    @Override
    protected Routine routine() {
        return Routine.FAILSAFE;
    }
}
