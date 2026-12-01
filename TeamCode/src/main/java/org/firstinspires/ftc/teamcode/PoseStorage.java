package org.firstinspires.ftc.teamcode;

import android.os.SystemClock;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;

/**
 * Hands the robot's field pose from Auto to TeleOp.
 * Static fields survive between OpModes as long as the robot isn't restarted,
 * so TeleOp starts knowing exactly where Auto left the robot.
 */
public class PoseStorage {
    // How long a saved pose counts as "recent" (Auto -> TeleOp is usually well under this)
    public static final long MAX_AGE_MS = 60_000;

    public static Pose2D currentPose = null; // SDK Pose2D carries its own units
    private static long savedAtMs = 0;

    /** Call from Auto every loop. */
    public static void save(Pose2D pose) {
        currentPose = pose;
        savedAtMs = SystemClock.elapsedRealtime();
    }

    /** True if Auto saved a pose in the last MAX_AGE_MS. */
    public static boolean isRecent() {
        return currentPose != null && SystemClock.elapsedRealtime() - savedAtMs < MAX_AGE_MS;
    }
}
