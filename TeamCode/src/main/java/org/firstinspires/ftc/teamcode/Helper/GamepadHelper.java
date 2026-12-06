package org.firstinspires.ftc.teamcode.Helper;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;
import java.util.HashMap;

// Used to manage toggle and button presses
public class GamepadHelper {

    private OpMode op;
    private Gamepad xbox;

    // previous states for detection. One set PER controller (not static), so gamepad1 and gamepad2
    // helpers don't overwrite each other's button presses.
    public HashMap<String, Boolean> prev = new HashMap<>();

    // output: 1 = rising, -1 = falling, 0 = none
    public HashMap<String, Integer> edge = new HashMap<>();

    /** Reads gamepad1. */
    public GamepadHelper(OpMode opmode){
        this(opmode, opmode.gamepad1);
    }

    /** Reads the given controller (e.g. opmode.gamepad2). */
    public GamepadHelper(OpMode opmode, Gamepad gamepad){
        op = opmode;
        xbox = gamepad;

        // face buttons
        init("a");
        init("b");
        init("x");
        init("y");

        // dpads
        init("dpad_up");
        init("dpad_down");
        init("dpad_left");
        init("dpad_right");

        // bumpers
        init("left_bumper");
        init("right_bumper");

        // start (Main: reset Pinpoint pose + IMU)
        init("start");
    }

    private void init(String key) {
        prev.put(key, false);
        edge.put(key, 0);
    }

    public void update() {

        // face buttons
        updateButton("a", xbox.a);
        updateButton("b", xbox.b);
        updateButton("x", xbox.x);
        updateButton("y", xbox.y);

        // dpad
        updateButton("dpad_up", xbox.dpad_up);
        updateButton("dpad_down", xbox.dpad_down);
        updateButton("dpad_left", xbox.dpad_left);
        updateButton("dpad_right", xbox.dpad_right);

        // bumpers
        updateButton("left_bumper", xbox.left_bumper);
        updateButton("right_bumper", xbox.right_bumper);

        updateButton("start", xbox.start);
    }

    private void updateButton(String name, boolean current) {
        boolean previous = prev.get(name);

        if (!previous && current) {
            edge.put(name, 1);   // rising
        } else if (previous && !current) {
            edge.put(name, -1);  // falling
        } else {
            edge.put(name, 0);   // none
        }

        prev.put(name, current);
    }
}