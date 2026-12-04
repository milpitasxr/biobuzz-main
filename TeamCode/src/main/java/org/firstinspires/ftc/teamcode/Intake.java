package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;


import org.firstinspires.ftc.teamcode.Helper.GamepadHelper;
public class Intake {
    DcMotorEx intake; // first 3 rollers
    DcMotorEx transfer; // last roller

    Servo scraperLeft;
    Servo scraperRight;

    public static double downl = 0.2;
    public static double downr = 0.75;

    public static double upl = 0.43;
    public static double upr = 0.5;

    public static double emergencyl = 0.6;
    public static double emergencyr = 0.3;

    OpMode op;
    GamepadHelper xbox;

    DigitalChannel laser;

    public static String intakeAction = "NULL";
    public static double power = 1;

    // ---------------- Auto-stop (only while the action is INTAKE) ----------------
    // How long the laser must see a ball, without a gap, before the intake stops
    public static double AUTO_STOP_SECONDS = 0.8;
    // Laser output level that means "ball". Flip this if your sensor reads the other way.
    public static boolean LASER_DETECT_STATE = true;

    // Runs for as long as a ball has been continuously detected
    ElapsedTime ballTimer = new ElapsedTime();
    boolean ballSeenLastLoop = false;


    public Intake(OpMode opmode, GamepadHelper gamepad){
        op = opmode;
        xbox = gamepad;

        // intakeAction is static, so clear whatever the last OpMode run left behind
        intakeAction = "NULL";

        intake = op.hardwareMap.get(DcMotorEx.class, "intake");
        transfer = op.hardwareMap.get(DcMotorEx.class, "transfer");

        scraperLeft = op.hardwareMap.get(Servo.class, "sLeft");
        scraperRight = op.hardwareMap.get(Servo.class, "sRight");


        laser = op.hardwareMap.get(DigitalChannel.class, "l");
        laser.setMode(DigitalChannel.Mode.INPUT);

        // Stop moving the rollers when set to 0 power
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void chooseAction(){
        // edge == 1 means the button was just pressed this loop
        // X = stop, A = intake, B = outtake everything, Y = shoot
        
        if(xbox.edge.get("x") == 1){
            intakeAction = "NULL";
        }
        if(xbox.edge.get("a") == 1){
            intakeAction = "INTAKE";
        }
        if(xbox.edge.get("b") == 1){
            intakeAction = "OUTAKE";
        }
        if(xbox.edge.get("y") == 1){
            intakeAction = "SHOOT";
        }
        if(xbox.edge.get("dpad_up") == 1){
            scraperUp();
        }
        if(xbox.edge.get("dpad_left") == 1){
            scraperEmergency();
        }
        if(xbox.edge.get("dpad_down") == 1){
            scraperDown();
        }
    }
    public void updateIntake(){
        chooseAction();
//        checkAutoStop();
        if(intakeAction.equals("INTAKE")){
            intake();
        }
        else if(intakeAction.equals("NULL")){
            stop();
        }
        else if(intakeAction.equals("OUTAKE")){
            outake();
        }else if(intakeAction.equals("SHOOT")){
            shoot();
        }
    }

    /** True when the laser distance sensor sees a ball. */
    private boolean ballDetected(){
        boolean laserSees = laser.getState() == LASER_DETECT_STATE;

        op.telemetry.addData("Laser sees ball", laserSees);
        return laserSees;
    }

    /** While intaking, stop once a ball has been detected for AUTO_STOP_SECONDS straight. */
    private void checkAutoStop(){
        // Only watch the sensors during INTAKE; any other action clears the timer
        if(!intakeAction.equals("INTAKE")){
            ballSeenLastLoop = false;
            return;
        }

        boolean ballSeen = ballDetected();
        if(ballSeen && !ballSeenLastLoop){
            ballTimer.reset(); // ball just showed up, start counting
        }
        ballSeenLastLoop = ballSeen;

        double heldFor = ballSeen ? ballTimer.seconds() : 0;
        op.telemetry.addData("Ball held (s)", heldFor);

        if(ballSeen && heldFor >= AUTO_STOP_SECONDS){
            intakeAction = "NULL";
            ballSeenLastLoop = false;
        }
    }

    // Methods to intake, stop, outtake and shoot
    public void intake(){
        intake.setPower(-power);
        transfer.setPower(0);
    }

    public void stop(){
        intake.setPower(0);
        transfer.setPower(0);
    }

    public void outake(){
        intake.setPower(power);
        transfer.setPower(power);
    }

    public void shoot(){
        intake.setPower(-power);
        transfer.setPower(power);
    }

    public void scraperDown(){
        scraperLeft.setPosition(downl);
        scraperRight.setPosition(downr);
    }

    public void scraperUp(){
        scraperLeft.setPosition(upl);
        scraperRight.setPosition(upr);
    }

    public void scraperEmergency(){
        scraperLeft.setPosition(emergencyl);
        scraperRight.setPosition(emergencyr);
    }

}
