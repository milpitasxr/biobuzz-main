package org.firstinspires.ftc.teamcode.Helper;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;

@TeleOp(name = "Test Motor", group = "Test")
public class testMotor extends OpMode{
    DcMotorEx intake;
    DcMotorEx transfer;
    DcMotorEx shot1;
    DcMotorEx shot2;

    NormalizedColorSensor color_sensor;
    DistanceSensor distSense;
    DigitalChannel laser;

    public static double power = 1;
    public static double speed = 1000;

    @Override
    public void init(){
//        intake = hardwareMap.get(DcMotorEx.class, "intake");
//        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        shot1 = hardwareMap.get(DcMotorEx.class, "s1");
        shot2 = hardwareMap.get(DcMotorEx.class, "s2");

        // set if it goes opposite way
//        shot1.setDirection(DcMotorSimple.Direction.REVERSE);
//        shot2.setDirection(DcMotorSimple.Direction.REVERSE);

        shot1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);
        shot2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.FLOAT);


//        color_sensor = hardwareMap.get(NormalizedColorSensor.class, "c");
//        laser = hardwareMap.get(DigitalChannel.class, "l");
//        distSense = (DistanceSensor) color_sensor;
    }

    @Override
    public void loop(){
        // true = high, false = low
//        boolean state = laser.getState();

        if (gamepad1.a){
//            intake.setPower(power);
            shot1.setVelocity(speed);
            shot2.setVelocity(speed);
        }
//        if (gamepad1.b){
//            intake.setPower(-power);
//            transfer.setPower(-power);
//        }
        if (gamepad1.y) {
//            intake.setPower(power);
//            transfer.setPower(-power);
            shot1.setPower(0);
            shot2.setPower(0);
        }
//        if (gamepad1.x){
//            intake.setPower(0);
//            transfer.setPower(0);
//        }

//        double distCM = distSense.getDistance(DistanceUnit.CM);
//        telemetry.addData("Distance", distCM);

        // high = detected
//        telemetry.addData("Laser", state);

        telemetry.addData("Shoot1 speed", shot1.getVelocity());
        telemetry.addData("Current", shot1.getCurrent(CurrentUnit.AMPS));

    }
}