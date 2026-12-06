package org.firstinspires.ftc.teamcode.auton;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * "Shooter Tune": puts the robot exactly where the real autos launch the preloads, so the shooter can be
 * tuned from there in TeleOp. From the same start (55, 9) facing 90 it drives the exact same first path
 * (6 in forward and 4 in right, to x 59 in line with the hive, still facing it). No launch, and the flywheel
 * stays off.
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
