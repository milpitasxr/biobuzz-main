package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "2 Tip" (red): the same as 2.5 Regular through tip 2 (launches 1-3: preloads, garden, second flower),
 * then it skips the alliance flower and the 4th launch, drives down the hive's left side and across to
 * the push line, and pushes the partner and parks.
 *
 * It is a complete auto: the shooter (PID holding Shooter.Vel), intake, status lights, telemetry and the
 * settings all come from TipAutoBase. Start at the original spot, (55, 9) facing 90. Red or blue: localizer.RED_ALLIANCE.
 */
@Autonomous(name = "2 Tip", group = "Pedro", preselectTeleOp = "Main")
public class Auto2Tip extends TipAutoBase {

    @Override
    protected Routine routine() {
        return Routine.TWO_TIPS;
    }
}
