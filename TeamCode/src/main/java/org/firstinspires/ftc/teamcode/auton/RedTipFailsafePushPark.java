package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Failsafe auto: the same as Red Tip Push Park through tip 2 (launches 1-3) and the alliance flower pickup,
 * but the 4th launch goes back to the SECOND launch spot and fires at the same cell as launches 2-3.
 * If some of those 8 balls missed, these 4 make up the tip. If tip 2 already happened, they are spare.
 * Then it drives down the hive's left side, pushes the partner and parks.
 *
 * It is a complete auto: the shooter (PID holding Shooter.Vel), intake, status lights, telemetry and the
 * Panels settings (group "RedTipPushPark") all come from RedTipPushPark. Same start pose (55, 9, facing 90).
 */
@Autonomous(name = "Red Tip Failsafe Push Park", group = "Pedro", preselectTeleOp = "Main")
public class RedTipFailsafePushPark extends RedTipPushPark {

    @Override
    protected Routine routine() {
        return Routine.FAILSAFE;
    }
}
