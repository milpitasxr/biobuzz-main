package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "2.5 Regular" (red): launches 1-3 score tip 1 and tip 2 (preloads, garden, second flower). Then it picks up
 * the alliance flower and fires the 4th launch from the FIRST launch spot at the SCORE cell, half of a third
 * tip. Then it pushes the partner and parks.
 *
 * It is a complete auto: the shooter (PID holding Shooter.Vel), intake, status lights, telemetry and the
 * settings all come from TipAutoBase. Start at the original spot, (55, 9) facing 90. Red or blue: localizer.RED_ALLIANCE.
 */
@Autonomous(name = "2.5 Regular", group = "Pedro", preselectTeleOp = "Main")
public class Auto2_5Regular extends TipAutoBase {

    @Override
    protected Routine routine() {
        return Routine.TWO_AND_A_HALF_TIPS;
    }
}
