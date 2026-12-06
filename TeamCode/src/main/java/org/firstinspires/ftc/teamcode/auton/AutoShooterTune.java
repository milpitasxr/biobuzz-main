package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "Shooter Tune": puts the robot exactly where the real autos launch the preloads, so the shooter can be
 * tuned from there in TeleOp. From the same start (55, 9) facing 90 it drives the exact same first path
 * (LAUNCH1_Y - 9 in forward, 6 in by default, and 4 in right to LAUNCH_X, the middle of the 3rd tile, still
 * facing 90). No launch, and the flywheel stays off.
 *
 * At the end it holds the spot for TUNE_SETTLE_MS (0.5 s) so it settles exactly there, then turns the drive
 * motors off with the brakes on, so it doesn't move again. Stop the auto and start TeleOp ("Main" is preselected).
 */
@Autonomous(name = "Shooter Tune", group = "Pedro", preselectTeleOp = "Main")
public class AutoShooterTune extends TipAutoBase {

    @Override
    protected Routine routine() {
        return Routine.SHOOTER_TUNE;
    }
}
