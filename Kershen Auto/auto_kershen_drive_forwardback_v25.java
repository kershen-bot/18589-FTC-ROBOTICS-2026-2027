// auto_kershen_drive_forwardback_v25 - START AT 0W. Move to between 0W and 0X, shoot 3 balls, then 1W, 1V, 1U, and park at 4.5U.
// BEGINNER BASICS:
//   Text after // is a comment. The robot ignores it; it is for people.
//   Every instruction ends with ;   and { } group instructions together.
//   double = a number with decimals.   Motor power: -1.0 (back) to 1.0 (forward), 0 = stop.
//
// "package" = the folder this file lives in
package org.firstinspires.ftc.teamcode;

// "import" brings in ready-made tools so we can use them
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

// Puts this program in the AUTONOMOUS list on the Driver Hub.
// The class name below must match the file name exactly.
// LinearOpMode = runs from top to bottom, one step at a time.
@Autonomous(name = "auto_kershen_drive_forwardback_v25", group = "StarterBot", preselectTeleOp = "Limelight_V13")
public class auto_kershen_drive_forwardback_v25 extends LinearOpMode {

    // "static final" = a value that never changes while the program runs
    // ===== TUNE HERE =====
    static final double DRIVE_POWER = 0.1125;   // forward speed (half of v24)
    static final double LEFT_POWER = 0.1125;    // sideways speed (half of v24)
    // The robot has no distance sensor, so it drives for a TIME. One field square (tile) is 24 inches.
    // CALIBRATE: drive one tile and change these until the robot goes exactly one tile.
    static final double TILE_FORWARD_SECONDS = 4.0;   // seconds to drive forward ONE tile
    static final double TILE_STRAFE_SECONDS = 5.2;    // seconds to slide sideways ONE tile (sliding is slower)
    static final double PAUSE_SECONDS = 0.3;    // stop between moves
    static final double RAMP_SECONDS = 0.25;    // gentle speed up / slow down (less wheel slip)
    static final double HEADING_GAIN = 0.8;     // keeps the robot straight; 0 = off

    // ===== FLAP = the "sign" servo in TeleOp (normal "Servo" mode) =====
    static final String FLAP_NAME = "celtics"; // TeleOp calls it SIGN; in "Configure Robot" it is celtics
    static final double FLAP_UP = 0.8;          // servo position when the flap is up

    // ===== LAUNCHER AND FEED SERVOS =====
    static final double TARGET_RPM = 1650.0;   // middle of 1500 to 1800 RPM
    static final double TICKS_PER_REV = 28.0;   // encoder ticks in one turn of the launcher motor
    static final double RPM_TOLERANCE = 150.0;   // ready anywhere from 1500 to 1800 RPM
    static final double STEADY_SECONDS = 0.2;   // speed must stay good this long before feeding
    static final double SPINUP_LIMIT = 4.0;     // give up if not at speed after this many seconds
    static final double FEED_SECONDS = 6.0;     // how long the feed servos run (enough for 3 balls)
    static final double RAMP_RUN_SECONDS = 6.0;  // how long the ramp motor runs (enough for 3 balls)
    static final double RAMP_POWER = 0.75;   // ramp motor power (75%)
    static final double FEED_POWER = 1.0;       // feed servo power
    static final double MAX_AUTO_SECONDS = 30.0; // the whole auto must fit in this

    private DcMotorEx launcher, ramp;
    private final ElapsedTime runtime = new ElapsedTime();   // time since Start
    private CRServo feedL, feedR;       // CRServo = a servo that spins like a motor

    // The robot parts: left front, right front, left back, right back motors,
    // and the IMU (sensor in the hub that knows which way we face)
    private DcMotorEx lf, rf, lb, rb;
    private IMU imu;
    private Servo flap;
    private CRServo susan, angle;       // lazy susan and launch angle: held still in auto

    private String shotResult = "not yet";   // stays on screen so you know if we shot

    // The program starts in runOpMode()
    @Override
    public void runOpMode() {
        // Read all of a hub's encoders in one go. This makes every loop faster.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // STEP 1: set up the motors (happens when you press INIT).
        // Names in quotes must match "Configure Robot".
        lf = motor("left_front_drive", REVERSE);
        rf = motor("right_front_drive", FORWARD);
        lb = motor("left_back_drive", REVERSE);
        rb = motor("right_back_drive", FORWARD);

        // The launcher uses its encoder so it can hold a VELOCITY (speed)
        launcher = motor("launcher", REVERSE);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // let the wheel coast to a stop
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        ramp = motor("ramp", REVERSE);

        feedL = hardwareMap.get(CRServo.class, "left_intake_servo");
        feedR = hardwareMap.get(CRServo.class, "right_intake_servo");
        feedR.setDirection(REVERSE);   // mirrored
        setFeed(0);

        // tryGet gives null (instead of crashing) if the name is not found
        flap = hardwareMap.tryGet(Servo.class, FLAP_NAME);
        if (flap != null) flap.setPosition(FLAP_UP);   // face up as soon as INIT is pressed

        // Same names as TeleOp. Keep the lazy susan stopped and the angle servo signal off.
        susan = hardwareMap.tryGet(CRServo.class, "lazy_susan_right");
        if (susan != null) susan.setPower(0);
        angle = hardwareMap.tryGet(CRServo.class, "feed_servo_1");
        if (angle != null) {
            angle.setPower(0);
            // switching the signal off stops it creeping (TeleOp does this too)
            if (angle instanceof CRServoImplEx) ((CRServoImplEx) angle).setPwmDisable();
        }

        // STEP 2: set up the IMU.
        // "try" = attempt this. "catch" = if it fails, do this instead of crashing.
        // LogoFacingDirection and UsbFacingDirection describe how the hub is mounted.
        try {
            imu = hardwareMap.get(IMU.class, "imu");
            boolean ok = imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP,
                    RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
            if (!ok) imu = null;   // it did not start, so do not trust it
        } catch (Exception e) {
            imu = null;   // null means "we do not have one"
        }

        // STEP 3: show live data while waiting for Start. "while" = repeat while this is true.
        while (opModeInInit()) {
            showTelemetry("Ready (press Start)", 0, 0);
        }
        waitForStart();
        if (isStopRequested()) return;     // STOP was pressed, so quit
        runtime.reset();                   // start counting the 30 seconds
        if (imu != null) imu.resetYaw();   // this direction is now 0 degrees.  != means "not equal"

        // STEP 4: the moves, in order. Field: letters V,W,X.. go left to right, numbers go up the field.
        // We start at 0W (bottom wall) with the front pointing up the field (toward row 5).
        // driveFor(forwardPower, leftPower, seconds, "name")
        // forwardPower: + forward, - back.   leftPower: + left, - right.
        if (flap != null) flap.setPosition(FLAP_UP);   // make sure the flap is still up
        launcher.setVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);   // start spinning the launcher NOW, while we drive

        // 1) slide RIGHT half a tile: between 0W and 0X
        driveFor(0, -LEFT_POWER, 0.5 * TILE_STRAFE_SECONDS, "Right to 0W-0X");
        pause(PAUSE_SECONDS);
        // 2) shoot the 3 balls (launcher + ramp + feed servos all on together)
        shoot();
        pause(PAUSE_SECONDS);
        // 3) forward one tile to row 1
        driveFor(DRIVE_POWER, 0, 1.0 * TILE_FORWARD_SECONDS, "Forward to row 1");
        pause(PAUSE_SECONDS);
        // 4) slide LEFT 2.5 tiles: passes 1W (0.5), then 1V (1.5), and stops at 1U (2.5)
        driveFor(0, LEFT_POWER, 2.5 * TILE_STRAFE_SECONDS, "Left to 1W, 1V, 1U");
        pause(PAUSE_SECONDS);
        // 5) forward 3.5 tiles: from row 1 to 4.5 on U = the park zone
        driveFor(DRIVE_POWER, 0, 3.5 * TILE_FORWARD_SECONDS, "Forward to 4.5U (park)");

        // STEP 5: finished. Keep showing data until Stop (or the 30 s auto timer ends).
        stopDrive();
        while (opModeIsActive()) {
            showTelemetry("Done", 0, 0);
        }
    }

    // A "method" is a named set of instructions.
    // "void" = it gives no answer back. This one drives for some seconds without turning.
    private void driveFor(double forward, double leftward, double seconds, String step) {
        ElapsedTime timer = new ElapsedTime();   // a stopwatch that starts now
        // Repeat until time is up or STOP is pressed.  && means "and"
        while (opModeIsActive() && timer.seconds() < seconds) {
            double t = timer.seconds();   // seconds since this move began
            // ease goes from 0.35 to 1.0: gentle at the start and end, full in the middle.
            // Range.clip keeps a number between a minimum and a maximum.
            double ease = Range.clip(Math.min(t, seconds - t) / RAMP_SECONDS, 0.35, 1.0);

            // yaw = how far we have turned. Positive = drifted left, so steer right.
            // "a ? b : c" means: if a is true use b, otherwise use c.
            double yaw = imu == null ? 0 : imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double turn = Range.clip(yaw * HEADING_GAIN, -0.2, 0.2);

            // mecanum wheels: to slide left, the diagonal pairs spin opposite ways
            double f = forward * ease;
            double l = leftward * ease;
            // if any wheel would need more than 1.0, shrink them all by the same amount
            double scale = Math.max(1.0, Math.abs(f) + Math.abs(l) + Math.abs(turn));
            lf.setPower((f - l + turn) / scale);
            lb.setPower((f + l + turn) / scale);
            rf.setPower((f + l - turn) / scale);
            rb.setPower((f - l - turn) / scale);

            showTelemetry(step, t, seconds);
        }
        stopDrive();
    }

    // Spin up the launcher, run the ramp and feed servos together, then stop everything
    private void shoot() {
        // setVelocity wants ticks per second, so convert from RPM
        launcher.setVelocity(TARGET_RPM * TICKS_PER_REV / 60.0);

        // wait until the launcher is close to the target speed AND stays there
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime steady = new ElapsedTime();   // how long the speed has been good
        boolean ready = false;   // boolean = true or false
        while (opModeIsActive() && !ready && timer.seconds() < SPINUP_LIMIT) {   // ! means "not"
            if (Math.abs(launcherRpm() - TARGET_RPM) > RPM_TOLERANCE) steady.reset();
            ready = steady.seconds() >= STEADY_SECONDS;
            showTelemetry("Spinning up", timer.seconds(), SPINUP_LIMIT);
        }

        // ALWAYS feed, even if the launcher never held its speed (that is what skipped the feed servos before)
        if (opModeIsActive()) {
            shotResult = ready ? "feeding" : "feeding (launcher NOT at speed)";
            // save enough time at the end for the drives after shooting (+ 0.5 s spare)
            double driveTime = 2.5 * TILE_STRAFE_SECONDS + 4.5 * TILE_FORWARD_SECONDS;
            double stopBy = MAX_AUTO_SECONDS - (driveTime + 3 * PAUSE_SECONDS + 0.5);
            // shooting comes first: if the drive is too long to fit in 30 s, still feed for the full time
            stopBy = Math.max(stopBy, runtime.seconds() + Math.max(RAMP_RUN_SECONDS, FEED_SECONDS));
            double longest = Math.max(RAMP_RUN_SECONDS, FEED_SECONDS);

            timer.reset();   // restart the stopwatch: ramp and feeders start together
            while (opModeIsActive() && timer.seconds() < longest && runtime.seconds() < stopBy) {
                // each one runs only until its own time is up
                ramp.setPower(timer.seconds() < RAMP_RUN_SECONDS ? RAMP_POWER : 0);
                setFeed(timer.seconds() < FEED_SECONDS ? FEED_POWER : 0);
                showTelemetry("Feeding", timer.seconds(), longest);
            }
            shotResult = ready ? "fed" : "fed (launcher was NOT at speed)";
        }

        ramp.setPower(0);
        setFeed(0);
        launcher.setPower(0);   // stop the launcher motor
    }

    // Current launcher speed in RPM
    private double launcherRpm() {
        return launcher.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    // Run both feed servos (0 = stop)
    private void setFeed(double power) {
        feedL.setPower(power);
        feedR.setPower(power);
    }

    // Telemetry = information sent to the Driver Hub screen
    private void showTelemetry(String step, double t, double total) {
        telemetry.addLine("AUTO VERSION 25 - 0W shoot, park 4.5U");   // proves the new code is on the robot
        telemetry.addData("Step", step);
        // %.2f = put a number here with 2 decimal places
        telemetry.addData("Time", "%.2f / %.2f s", t, total);
        if (imu != null) {
            telemetry.addData("Heading", "%.1f deg", imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        } else {
            telemetry.addData("Heading", "IMU NOT FOUND");
        }
        telemetry.addData("Launcher", "%.0f RPM (target %.0f)", launcherRpm(), TARGET_RPM);
        telemetry.addData("Shot", shotResult);
        telemetry.addData("Flap", flap == null ? "NOT FOUND - check FLAP_NAME" : FLAP_NAME + " set to " + flap.getPosition());
        // lists every servo name in "Configure Robot", to help find the flap
        if (!isStarted()) telemetry.addData("Servo names", hardwareMap.getAllNames(Servo.class).toString());
        telemetry.addData("Auto time", "%.1f / %.0f s", runtime.seconds(), MAX_AUTO_SECONDS);
        showMotor("Left front", lf);
        showMotor("Right front", rf);
        showMotor("Left back", lb);
        showMotor("Right back", rb);
        // Check each voltage sensor and keep the highest reading (only before Start: it is slow)
        if (!isStarted()) {
            double volts = 0;
            for (VoltageSensor vs : hardwareMap.voltageSensor) volts = Math.max(volts, vs.getVoltage());
            telemetry.addData("Battery", "%.1f V", volts);
        }
        telemetry.update();   // nothing shows on screen until you call this
    }

    // One line per motor. pwr = power, enc = how far it has turned,
    // t/s = speed in encoder ticks per second.  %d = whole number, %.0f = no decimals.
    private void showMotor(String label, DcMotorEx m) {
        telemetry.addData(label, "pwr %.2f | enc %d | %.0f t/s",
                m.getPower(), m.getCurrentPosition(), m.getVelocity());
    }

    // Wait without driving
    private void pause(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) showTelemetry("Pause", timer.seconds(), seconds);
    }

    // Set all four drive motors to zero power
    private void stopDrive() {
        lf.setPower(0);
        rf.setPower(0);
        lb.setPower(0);
        rb.setPower(0);
    }

    // Set up one motor, then "return" it (hand it back) so we can use it
    private DcMotorEx motor(String name, DcMotorSimple.Direction direction) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);   // find it by name
        m.setDirection(direction);
        m.setZeroPowerBehavior(BRAKE);                       // resist rolling at 0 power
        m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);   // encoder counts start at 0
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);      // we set the power ourselves
        return m;
    }
}
