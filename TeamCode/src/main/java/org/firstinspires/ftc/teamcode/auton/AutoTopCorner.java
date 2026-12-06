package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "Top Corner", red and blue (localizer.RED_ALLIANCE picks; the Driver Hub shows which at INIT):
 * starts in the corner on the far wall, on the side-wall side: back on the far wall, side on the side wall,
 * facing the hive (red: Pedro (8, 132.5) heading 270, the top-left corner in the visualizer; blue: the same
 * corner turned around, (133.5, 9) heading 90).
 *
 * It drives to the normal second launch spot, waits until TOP_CORNER_SHOOT_AT_S (6 s) into auto so the
 * partner's preload tip has happened, shoots its preloads at the cell that is up after that tip (the same cell
 * as the main autos' tip 2 shots), then parks partly in the loading zone on the side wall. Done by about 10 s.
 *
 * Everything else (shooter, turret held forward, lights, Timeline) is the same as the other autos (TipAutoBase).
 */
@Autonomous(name = "Top Corner", group = "Pedro", preselectTeleOp = "Main")
public class AutoTopCorner extends TipAutoBase {

    @Override
    protected Routine routine() {
        return Routine.TOP_CORNER;
    }
}
