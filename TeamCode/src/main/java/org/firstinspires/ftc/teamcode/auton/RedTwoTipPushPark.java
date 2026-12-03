package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * 2-tip auto: the same as Red Tip Push Park through tip 2 (launches 1-3: preloads, garden, second
 * flower), then it skips the alliance flower and the fourth launch, drives down the hive's left side
 * and across to the push line, and pushes the partner and parks.
 *
 * It is a complete auto: the shooter (PID holding Shooter.Vel), intake, status lights, telemetry and the
 * Panels settings (group "RedTipPushPark") all come from RedTipPushPark. Same start pose (55, 9, facing 90).
 */
@Autonomous(name = "Red 2 Tip Push Park", group = "Pedro", preselectTeleOp = "Main")
public class RedTwoTipPushPark extends RedTipPushPark {

    @Override
    protected Routine routine() {
        return Routine.TWO_TIPS;
    }
}
