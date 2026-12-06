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

    public static double downl = 0.03;
    public static double downr = 0.97;

    public static double upl = 0.35;
    public static double upr = 0.65;

    public static double emergencyl = 0.55;
    public static double emergencyr = 0.45;

    OpMode op;
    GamepadHelper xbox;        // gamepad1: intake / outtake / shoot / stop
    GamepadHelper scraperPad;  // gamepad2: scraper positions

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


    /** One controller for everything (Auto uses this; it never presses buttons). */
    public Intake(OpMode opmode, GamepadHelper gamepad){
        this(opmode, gamepad, gamepad);
    }

    /** @param driver intake buttons (gamepad1)   @param scraperPad scraper buttons (gamepad2) */
    public Intake(OpMode opmode, GamepadHelper driver, GamepadHelper scraperPad){
        op = opmode;
        xbox = driver;
        this.scraperPad = scraperPad;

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
        // gamepad1: X = stop, A = intake, B = outtake everything, Y = shoot
        // gamepad2: dpad up = scraper up, dpad left = emergency, dpad down = scraper down (scraper only)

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
        if(scraperPad.edge.get("dpad_up") == 1){
            scraperUp();
        }
        if(scraperPad.edge.get("dpad_left") == 1){
            scraperEmergency();
        }
        if(scraperPad.edge.get("dpad_down") == 1){
            scraperDown();  // scraper only: gamepad1 starts/stops the intake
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

    // ---------------- 5 A INSTANT CUTOFF from INTAKE MOTOR CURRENT (also the 4-ball signal) ----------------
    // Any time the intake motor is running (intake, outtake or shoot) and draws STOP_CURRENT_AMPS or more,
    // the intake turns off THAT loop. Press A / B / Y to restart it.
    // While intaking, hitting it means the rollers are pushing on a full stack, so it also marks 4 balls (right LED).
    // Tune live in Panels: watch "Intake current (A)" with 3 balls vs 4.
    public static double STOP_CURRENT_AMPS = 5.0;
    // Start-up surge: the motor pulls well over 5 A for a moment every time it starts or reverses (A, B, Y).
    // The cutoff ignores the current for this long after the action changes, then it's instant again.
    // Still trips on start-up -> raise it. Real jams take too long to stop -> lower it.
    public static double STOP_SPINUP_IGNORE_SECONDS = 0.25;
    public static double EMPTYING_SECONDS = 0.15;      // SHOOT / OUTAKE must run this long before "full" clears

    ElapsedTime actionTimer = new ElapsedTime();  // time since intakeAction last changed
    String lastAction = "NULL";
    double intakeAmps = 0;
    boolean full = false;                         // the 4-ball answer (stays set after the motor stops)
    int cutoffCount = 0;                          // how many times the 5 A cutoff has fired this OpMode
    double lastCutoffAmps = 0;                    // the reading that tripped it last (A)

    /** Reads the intake current, applies the 5 A cutoff, and updates `full`. Runs at the end of updateIntake(). */
    private void updateLoadState(){
        intakeAmps = intake.getCurrent(CurrentUnit.AMPS);
        if (!intakeAction.equals(lastAction)) {   // action just changed: restart its timer
            actionTimer.reset();
            lastAction = intakeAction;
        }

        // Cutoff: motor running and at or over STOP_CURRENT_AMPS -> off NOW
        boolean running = !intakeAction.equals("NULL");
        if (running && actionTimer.seconds() >= STOP_SPINUP_IGNORE_SECONDS && intakeAmps >= STOP_CURRENT_AMPS) {
            if (intakeAction.equals("INTAKE")) full = true; // stalled on the stack = 4 balls
            cutoffCount++;
            lastCutoffAmps = intakeAmps;
            intakeAction = "NULL";
            stop();
            return;
        }

        if (intakeAction.equals("SHOOT") || intakeAction.equals("OUTAKE")) {
            // Balls are leaving: once that has run a moment, we're no longer at 4 (a quick tap of Y won't clear it)
            if (actionTimer.seconds() >= EMPTYING_SECONDS) full = false;
        }
        // "NULL" (stopped): keep `full` as it is. The motor draws ~0 A now, so current can't tell us anything.
    }

    /** True when the robot holds 4 balls (from the intake current). */
    public boolean isFull(){
        return full;
    }

    /** Intake motor current from the last loop (A), for tuning STOP_CURRENT_AMPS. */
    public double getIntakeAmps(){
        return intakeAmps;
    }

    /** How many times the STOP_CURRENT_AMPS cutoff has shut the intake off this OpMode. */
    public int getCutoffCount(){
        return cutoffCount;
    }

    /** The current (A) that tripped the cutoff last time, or 0 if it never has. */
    public double getLastCutoffAmps(){
        return lastCutoffAmps;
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
