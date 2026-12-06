package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "Blue 3 Tip Fallback": the red "3 Tip Fallback" turned 180 deg around the middle of the field for the BLUE side (blue drivers on the
 * far wall). Same paths, waits, shots and settings, all from TipAutoBase. Start at the blue original spot:
 * back on the blue wall, facing the hive, at Pedro (86.5, 132.5) heading 270 (the Driver Hub shows it at INIT).
 */
@Autonomous(name = "Blue 3 Tip Fallback", group = "Pedro", preselectTeleOp = "Main")
public class Auto3TipFallbackBlue extends Auto3TipFallback {

    @Override
    protected boolean blue() {
        return true;
    }
}
