package org.firstinspires.ftc.teamcode.Helper;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Scraper")
public class TestServo extends OpMode {
    Servo left;

    @Override
    public void init() {
        left = hardwareMap.get(Servo.class, "lScraper");
    }

    @Override
    public void loop() {
        left.setPosition(gamepad1.left_stick_x);
//        if (gamepad1.a){
//            left.setPosition(0.5);
//        }
//        if (gamepad1.b){
//            left.setPosition(0.75);
//        }
//        if (gamepad1.y){
//            left.setPosition(0.25);
//        }
    }
}
