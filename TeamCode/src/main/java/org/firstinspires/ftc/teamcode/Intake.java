package org.firstinspires.ftc.teamcode;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Helper.GamepadHelper;

@Configurable
public class Intake {
    DcMotorEx intake; // first 3 rollers
    DcMotorEx transfer; // last roller

    Servo scraperLeft;
    Servo scraperRight;

    public static double downl = 0.05;
    public static double downr = 0.95;

    public static double upl = 0.35;
    public static double upr = 0.65;

    public static double emergencyl = 0.55;
    public static double emergencyr = 0.45;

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
            intakeAction = "INTAKE";  // scraper down = start intaking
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
        updateLoadState();
    }

    // ---------------- Full load from INTAKE MOTOR CURRENT (right LED) ----------------
    // With 4 balls in, the rollers push against a full stack and the intake motor draws more current.
    // Tune live in Panels: watch "Intake current (A)" with 0-3 balls and with 4, put the threshold between.
    public static double FULL_CURRENT_AMPS = 4.0;      // amps that mean "4 balls" (placeholder, TUNE)
    public static double FULL_CONFIRM_SECONDS = 0.25;  // current must stay above the threshold this long
    public static double SPINUP_IGNORE_SECONDS = 0.4;  // ignore the start-up spike right after INTAKE begins
    public static double EMPTYING_SECONDS = 0.15;      // SHOOT / OUTAKE must run this long before "full" clears
    public static boolean AUTO_STOP_WHEN_FULL = true;  // (unused while auto-stop is commented out in updateLoadState)

    ElapsedTime actionTimer = new ElapsedTime();  // time since intakeAction last changed
    ElapsedTime overTimer = new ElapsedTime();    // time since the current went above FULL_CURRENT_AMPS
    boolean overLastLoop = false;                 // was the current above the threshold last loop?
    String lastAction = "NULL";
    double intakeAmps = 0;
    boolean full = false;                         // the 4-ball answer (stays set after the motor stops)

    /** Reads the intake current and updates `full`. Runs at the end of updateIntake(). */
    private void updateLoadState(){
        intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
        if (!intakeAction.equals(lastAction)) {   // action just changed: restart its timer
            actionTimer.reset();
            lastAction = intakeAction;
        }
        boolean over = intakeAmps >= FULL_CURRENT_AMPS;
        if (over && !overLastLoop) overTimer.reset(); // just went over: start timing how long it stays
        overLastLoop = over;

        if (intakeAction.equals("INTAKE")) {
            // Past the start-up spike AND over the threshold long enough = rollers pushing on a full stack
            boolean pastSpinup = actionTimer.seconds() >= SPINUP_IGNORE_SECONDS;
            if (pastSpinup && over && overTimer.seconds() >= FULL_CONFIRM_SECONDS) {
                full = true;
                // Auto-stop OFF for now: the driver stops the intake. Uncomment to stop it once 4 balls are in.
                // if (AUTO_STOP_WHEN_FULL) intakeAction = "NULL"; // stop stalling against the stack
            }
        } else if (intakeAction.equals("SHOOT") || intakeAction.equals("OUTAKE")) {
            // Balls are leaving: once that has run a moment, we're no longer at 4 (a quick tap of Y won't clear it)
            if (actionTimer.seconds() >= EMPTYING_SECONDS) full = false;
        }
        // "NULL" (stopped): keep `full` as it is. The motor draws ~0 A now, so current can't tell us anything.
    }

    /** True when the robot holds 4 balls (from the intake current). */
    public boolean isFull(){
        return full;
    }

    /** Intake motor current from the last loop (A), for tuning FULL_CURRENT_AMPS. */
    public double getIntakeAmps(){
        return intakeAmps;
    }

    /** True while the feed is pushing balls into the shooter (Y = SHOOT). */
    public boolean isShooting(){
        return intakeAction.equals("SHOOT");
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
        transfer.setPower(-power);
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
