// TeleOp_Limelight_V10_Daniel - BETA 2026-12-05. Driver Hub first line: "Limelight_V10 (LOCKS ONE TAG)".
// V10 = V9 + LOCK ONTO ONE TAG: picks the tag nearest the middle, then follows that SAME ID until it is gone for 0.5 s; other tags are ignored.
//   Pad 2 right-stick PRESS (R3) = release the lock and pick again. (Pad 2 X is already "intake out", so R3 is used.)
// V10 FIXES vs V8: the NO-RESPONSE watchdog paused the susan every 0.8 s (looked like "tracks, then stops"): now 2.5 s window + 0.4 s pause;
//   0.4 s lost-tag grace (keeps turning), tx smoothing, pad 2 Y = BLUE/RED switch (starts BLUE), screen says WHY the susan is stopped.
// V8 FIXES vs V7: (1) no more early "clamp" (the 30 deg angle is only a guess, so the limit is OFF by default: LIMIT_ON),
//   (2) groups of 2-4 tags no longer make the target jump (GROUP AVERAGE or a locked tag), (3) stronger minimum power + hysteresis,
//   (4) wrong-direction auto-flip and a "NO RESPONSE" watchdog, (5) tracking no longer needs res.isValid(), (6) screen shows tx and the susan power.
// = the V105 driving controls EXACTLY as on the controls chart (pad 1 + pad 2 mirror + susan stick + sign switch)
//   + AUTO AIM ALWAYS ON: the Limelight finds AprilTag IDs 38-45 and turns the lazy susan ("lazy_susan_right") toward the tag by itself.
//   Pad 2 right stick X = susan by hand and always wins. Share also marks the susan as "centred" (its angle is only an ESTIMATE, it drifts, limit 30 deg each side for the auto aim).
// CONTROLLER 1 (PlayStation): left stick drive, right stick turn, Share = field-centric ON + set front, Cross = slow
//   L2 = intake + ramp     L1 = 2 feed servos     Square = intake + feed servos OUT     Circle = ramp reverse
//   R2 = flywheel (power shown on screen)   D-pad up/down HOLD = angle   D-pad left/right = flywheel power -/+ 5%
// CONTROLLER 2 (Xbox): L2 / LB / X / B / D-pad / R2 = same as controller 1, right stick X = lazy susan by hand, A = sign switch (press: down, press again: up)
package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.CRServoImplEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.List;

@TeleOp(name = "Limelight_V10", group = "StarterBot")
public class TeleOp_Limelight_V10_Daniel extends OpMode {
    static final String VERSION = "Limelight_V10 (LOCKS ONE TAG)";

    // ===== NAMES (must match Configure Robot) =====
    static final String LF = "left_front_drive", RF = "right_front_drive", LB = "left_back_drive", RB = "right_back_drive";
    static final String INTAKE = "intake", RAMP = "ramp", LAUNCHER = "launcher";
    static final String FEED_L = "left_intake_servo", FEED_R = "right_intake_servo"; // 2 servos: ramp -> launcher
    static final String ANGLE = "feed_servo_1";      // launch-angle piece (named feed_servo_1 in the config)
    static final String SUSAN = "lazy_susan_right";  // lazy susan: RIGHT servo only
    static final String SIGN = "celtics";
    static final String LIMELIGHT = "limelight";

    // ===== DIRECTIONS (flip if something runs backwards) =====
    static final DcMotorSimple.Direction LF_DIR = REVERSE, LB_DIR = REVERSE, RF_DIR = FORWARD, RB_DIR = FORWARD;
    static final DcMotorSimple.Direction INTAKE_DIR = FORWARD, RAMP_DIR = REVERSE, LAUNCHER_DIR = REVERSE;
    static final boolean FEED_LEFT_REVERSED = false, FEED_RIGHT_REVERSED = true; // both flipped from before. If the 2 servos fight, flip ONE. // the 2 feed servos FIGHT each other? set false
    static final boolean ANGLE_REVERSED = false;     // D-pad UP moves the angle DOWN? set true
    static final boolean SUSAN_REVERSED = false;     // stick right turns it left? set true

    // ===== SPEEDS / POSITIONS (tune here) =====
    static final double INTAKE_POWER = 1.0, RAMP_POWER = 1.0, FEED_POWER = 1.0;
    static final double LAUNCHER_START_POWER = 1.0, LAUNCHER_STEP = 0.05;
    static final double ANGLE_POWER = 1.0;   // continuous servo speed while D-pad up/down is held
    static final double SUSAN_POWER = 1.0;
    static final double SIGN_DOWN = 0.05, SIGN_UP = 0.8, SIGN_SPEED = 100.0;   // sign positions (starts UP; A toggles down/up)
    static final double TICKS_PER_REV = 28.0;
    static final double DEADZONE = 0.25, TURN_DEADZONE = 0.10, STRAIGHT_SNAP = 0.35, TURN_SCALE = 0.9, SLOW = 0.4, TRIGGER = 0.1;
    static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ===== LIMELIGHT AUTO AIM (tune here) =====
    static final boolean AUTO_AIM = true;             // false = never move the susan by itself
    static final int    PIPELINE = 0;                 // must be the AprilTag pipeline (Limelight web page)
    static final int    BLUE_MIN = 38, BLUE_MAX = 45;      // BLUE tags (38-41 confirmed in the manual, 42-45 = my guess)
    static final int    RED_MIN = 0, RED_MAX = 7;          // RED tags: UNCONFIRMED guess (manual names only 0 and 7)
    static final boolean START_BLUE = true;            // pad 2 Y switches BLUE / RED
    static final double LOST_GRACE_S = 0.4, TX_SMOOTH = 0.5;   // keep turning this long after the tag is lost; 0.5 = average of old and new tx
    static final boolean ANY_TAG = false;             // true = aim at ANY tag it sees (to test the pipeline)
    static final boolean USE_GROUP_AVERAGE = false;    // true = aim at the MIDDLE of all tags 38-45 in view (no jumping). false = lock onto ONE tag
    static final double LOCK_LOST_S = 0.5;            // (single-tag mode) only pick a new tag after the locked one is gone this long
    static final boolean LIMIT_ON = false;            // true = auto aim stops at +-MAX_DEG of the ESTIMATE (the estimate is a guess, it clamped too early in V7)
    static final double MAX_DEG = 30.0;
    static final double SUSAN_DEG_PER_S_AT_FULL = 90.0; // GUESS: only used for the estimate on screen
    static final double TRACK_KP = 0.03, TRACK_MAX = 0.35, TRACK_MIN = 0.10;   // power = KP*tx, at least MIN (servo dead zone), at most MAX
    static final boolean TRACK_REVERSED = false;      // starting direction. It flips itself if tx grows while turning
    static final double DEADBAND_DEG = 1.5, HOLD_DEG = 1.0;   // start moving outside 1.5 deg, stop inside 1.0 deg
    static final double MAX_STALE_MS = 250;
    static final double CHECK_S = 2.5, PROGRESS_DEG = 0.5, NO_RESP_PAUSE_S = 0.4;   // watchdog window
    static final int    POLL_HZ = 50;

    private DcMotorEx lf, rf, lb, rb, intake, ramp, launcher;
    private CRServo feedL, feedR, susan, angleCr;
    private Servo sign;
    private IMU imu;
    private Limelight3A limelight;
    private boolean llFailed = false;
    private int lockId = -1; private double lockSeenT = -99;
    private boolean aiming = false, watching = false;
    private double watchT = 0, watchTx = 0, pauseUntil = 0, trackSign = TRACK_REVERSED ? -1 : 1;
    private int flips = 0, noResp = 0;
    private boolean r3Was = false;
    private boolean blueTeam = START_BLUE, yWas = false, hadTag = false;
    private int tagMin = START_BLUE ? BLUE_MIN : RED_MIN, tagMax = START_BLUE ? BLUE_MAX : RED_MAX;
    private double txF = 0, lastSeenT = -99, lastCmd = 0;
    private double estDeg = 0;   // ESTIMATED susan angle from centre (+ = right). Drifts!
    private final List<String> missing = new ArrayList<>();
    private double launcherPower = LAUNCHER_START_POWER, signPos = SIGN_UP, peakWatts = 0;
    private boolean fieldCentric = false;   // robot-centric until Share is pressed (as on the controls chart)
    private boolean leftWas, rightWas, angleMoving, aWas, signDown;
    private double lastT = 0;

    @Override
    public void init() {
        try {
            imu = hardwareMap.get(IMU.class, "imu");
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
            imu.resetYaw();
        } catch (Exception e) { imu = null; missing.add("imu"); }
        lf = motor(LF, LF_DIR, BRAKE);
        rf = motor(RF, RF_DIR, BRAKE);
        lb = motor(LB, LB_DIR, BRAKE);
        rb = motor(RB, RB_DIR, BRAKE);
        intake = motor(INTAKE, INTAKE_DIR, BRAKE);
        ramp = motor(RAMP, RAMP_DIR, BRAKE);
        launcher = motor(LAUNCHER, LAUNCHER_DIR, FLOAT);
        feedL = find(CRServo.class, FEED_L);
        feedR = find(CRServo.class, FEED_R);
        if (feedL != null && FEED_LEFT_REVERSED) feedL.setDirection(REVERSE);
        if (feedR != null && FEED_RIGHT_REVERSED) feedR.setDirection(REVERSE);
        susan = find(CRServo.class, SUSAN);
        if (susan != null && SUSAN_REVERSED) susan.setDirection(REVERSE);
        angleCr = find(CRServo.class, ANGLE);   // continuous: NO positions, only speed. 0 = stopped.
        if (angleCr != null && ANGLE_REVERSED) angleCr.setDirection(REVERSE);
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT);
            limelight.setPollRateHz(POLL_HZ);
            limelight.pipelineSwitch(PIPELINE);
            limelight.start();
        } catch (Exception e) { limelight = null; missing.add(LIMELIGHT); }
        sign = find(Servo.class, SIGN);   // the sign is the ONE positional servo
        if (sign != null) sign.setPosition(signPos);
        idle(angleCr);
        cr(feedL, 0); cr(feedR, 0); cr(susan, 0);
        telemetry.addLine(VERSION);
        if (!missing.isEmpty()) telemetry.addData("NOT IN CONFIG", missing.toString());
    }

    @Override
    public void start() { lastT = getRuntime(); }

    @Override
    public void loop() {
        double now = getRuntime();
        double dt = Math.min(Math.max(now - lastT, 0), 0.1);
        lastT = now;
        telemetry.addLine(VERSION);
        if (!missing.isEmpty()) telemetry.addData("NOT IN CONFIG", missing.toString());

        // ----- DRIVE (controller 1) -----
        double scale = gamepad1.a ? SLOW : 1.0;
        double fy = -dz(gamepad1.left_stick_y, DEADZONE), sx = dz(gamepad1.left_stick_x, DEADZONE);
        if (Math.abs(fy) > 0.3 && Math.abs(sx) < STRAIGHT_SNAP) sx = 0;
        if (gamepad1.back) { peakWatts = 0; if (imu != null) imu.resetYaw(); fieldCentric = true; estDeg = 0; }   // Share = set front AND switch field-centric ON (+ susan is centred now)
        if (imu != null && fieldCentric) {
            double h = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double x2 = sx * Math.cos(-h) - fy * Math.sin(-h);
            double y2 = sx * Math.sin(-h) + fy * Math.cos(-h);
            sx = x2; fy = y2;
        }
        double rx = dz(gamepad1.right_stick_x, TURN_DEADZONE);
        double t = (0.5 * rx + 0.5 * Math.signum(rx) * rx * rx) * TURN_SCALE * scale;
        drive(fy * scale * (1.0 - 0.4 * Math.abs(t)), sx * scale, t);

        // ----- INTAKE + 2 FEED SERVOS + RAMP: L2 runs all; Square/X out (either controller) -----
        boolean in = gamepad1.left_trigger > TRIGGER || gamepad2.left_trigger > TRIGGER;  // L2 = intake + ramp ONLY
        boolean out = gamepad1.x || gamepad2.x;                                        // Square / X = intake + feed servos OUT
        double ip = out ? -1 : (in ? 1 : 0);
        pw(intake, ip * INTAKE_POWER);
        boolean feedBtn = gamepad1.left_bumper || gamepad2.left_bumper;   // L1 / LB = the 2 feed servos (into the turret)
        double fp = out ? -1 : (feedBtn ? 1 : 0);
        cr(feedL, fp * FEED_POWER);
        cr(feedR, fp * FEED_POWER);

        // ----- RAMP: L1 forward, Circle/B reverse (either controller) -----
        double rp = (gamepad1.b || gamepad2.b) ? -1 : ((in && !out) ? 1 : 0);   // L2 runs the ramp (with the intake)
        pw(ramp, rp * RAMP_POWER);

        // ----- FLYWHEEL: R2 on controller 1. D-pad left/right = power -/+ 5% (either controller) -----
        boolean l = gamepad1.dpad_left || gamepad2.dpad_left, r = gamepad1.dpad_right || gamepad2.dpad_right;
        if (r && !rightWas) launcherPower = Range.clip(launcherPower + LAUNCHER_STEP, 0.3, 1.0);
        if (l && !leftWas) launcherPower = Range.clip(launcherPower - LAUNCHER_STEP, 0.3, 1.0);
        leftWas = l; rightWas = r;
        boolean fire = gamepad1.right_trigger > TRIGGER || gamepad2.right_trigger > TRIGGER;
        pw(launcher, fire ? launcherPower : 0);
        double rpm = launcher == null ? 0 : Math.abs(launcher.getVelocity()) * 60.0 / TICKS_PER_REV;

        // ----- ANGLE: hold D-pad up/down (either controller), moves slowly -----
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up, down = gamepad1.dpad_down || gamepad2.dpad_down;
        double ap = ((up ? 1 : 0) - (down ? 1 : 0)) * ANGLE_POWER;   // hold = moves slowly, let go = stops
        hold(angleCr, ap);   // signal is fully OFF unless D-pad is held

        // ----- LAZY SUSAN: controller 2 right stick X by hand (always wins). Otherwise AUTO AIM at tags 38-45 -----
        if (gamepad2.y && !yWas) { blueTeam = !blueTeam; tagMin = blueTeam ? BLUE_MIN : RED_MIN; tagMax = blueTeam ? BLUE_MAX : RED_MAX; lockId = -1; hadTag = false; }
        yWas = gamepad2.y;
        if (gamepad2.right_stick_button && !r3Was) { lockId = -1; lockSeenT = -99; hadTag = false; }   // R3 = release the lock
        r3Was = gamepad2.right_stick_button;
        double s2 = gamepad2.right_stick_x;
        boolean resultNull = true, valid = false, seen = false;
        int fidCount = 0, id = -1, inRange = 0;
        double tx = 0, ty = 0, stale = -1;
        StringBuilder ids = new StringBuilder();
        if (limelight != null && !llFailed) {
            try {
                LLResult res = limelight.getLatestResult();
                if (res != null) {
                    resultNull = false;
                    valid = res.isValid();
                    stale = res.getStaleness();
                    List<LLResultTypes.FiducialResult> tags = res.getFiducialResults();
                    if (tags != null) fidCount = tags.size();
                    if (stale < MAX_STALE_MS && tags != null) {
                        List<LLResultTypes.FiducialResult> ok = new ArrayList<>();
                        for (LLResultTypes.FiducialResult f : tags) {
                            ids.append(ids.length() == 0 ? "" : ",").append(f.getFiducialId());
                            if (ANY_TAG || (f.getFiducialId() >= tagMin && f.getFiducialId() <= tagMax)) ok.add(f);
                        }
                        inRange = ok.size();
                        if (!ok.isEmpty()) {
                            if (USE_GROUP_AVERAGE) {
                                double sx2 = 0, sy2 = 0; int low = 999;
                                for (LLResultTypes.FiducialResult f : ok) { sx2 += f.getTargetXDegrees(); sy2 += f.getTargetYDegrees(); low = Math.min(low, f.getFiducialId()); }
                                seen = true; id = low; tx = sx2 / ok.size(); ty = sy2 / ok.size();
                            } else {
                                LLResultTypes.FiducialResult pick = null;
                                for (LLResultTypes.FiducialResult f : ok) if (f.getFiducialId() == lockId) pick = f;
                                if (pick != null) lockSeenT = now;
                                else if (lockId < 0 || now - lockSeenT > LOCK_LOST_S) {
                                    for (LLResultTypes.FiducialResult f : ok) if (pick == null || Math.abs(f.getTargetXDegrees()) < Math.abs(pick.getTargetXDegrees())) pick = f;
                                    lockId = pick.getFiducialId(); lockSeenT = now; hadTag = false;
                                }
                                if (pick != null) { seen = true; id = pick.getFiducialId(); tx = pick.getTargetXDegrees(); ty = pick.getTargetYDegrees(); }
                            }
                        }
                    }
                }
            } catch (Exception e) { llFailed = true; seen = false; }
        }
        if (seen) { txF = hadTag ? txF + TX_SMOOTH * (tx - txF) : tx; hadTag = true; tx = txF; lastSeenT = now; }
        else if (now - lastSeenT > LOST_GRACE_S) hadTag = false;
        double susanCmd = 0;
        String aim, why = "";
        boolean hand = Math.abs(s2) > 0.15;
        if (hand) { susanCmd = s2 * SUSAN_POWER; aim = "BY HAND (pad 2 stick)"; aiming = false; watching = false; }
        else if (!AUTO_AIM) { aim = "auto aim OFF"; why = "AUTO_AIM is false"; }
        else if (now < pauseUntil) { aim = "WATCHDOG pause (tx not getting smaller: camera on the susan?)"; why = "WATCHDOG"; watching = false; }
        else if (seen) {
            double a2 = Math.abs(tx);
            if (a2 > DEADBAND_DEG || (aiming && a2 > HOLD_DEG)) {
                aiming = true;
                double p = Range.clip(TRACK_KP * tx, -TRACK_MAX, TRACK_MAX);
                if (Math.abs(p) < TRACK_MIN) p = Math.signum(p) * TRACK_MIN;
                susanCmd = p * trackSign;
                aim = "AIMING";
                if (!watching) { watching = true; watchT = now; watchTx = a2; }
                else if (now - watchT >= CHECK_S) {
                    if (a2 < watchTx - PROGRESS_DEG) { watchT = now; watchTx = a2; }                       // getting closer: fine
                    else if (a2 > watchTx + PROGRESS_DEG && flips < 2) { trackSign = -trackSign; flips++; watchT = now; watchTx = a2; aim = "AIMING (flipped direction)"; susanCmd = -susanCmd; }
                    else { pauseUntil = now + NO_RESP_PAUSE_S; watching = false; noResp++; susanCmd = 0; aim = "WATCHDOG pause"; why = "WATCHDOG"; }
                }
            } else { aiming = false; watching = false; flips = 0; aim = "ON TARGET"; why = "IN DEADBAND (tx " + String.format("%.1f", tx) + " deg, within " + HOLD_DEG + "-" + DEADBAND_DEG + ")"; }
        } else if (aiming && now - lastSeenT <= LOST_GRACE_S) {
            susanCmd = lastCmd; aim = "tag lost - keeps last move (" + String.format("%.2f", LOST_GRACE_S - (now - lastSeenT)) + " s left)";
        } else { aiming = false; watching = false; aim = "searching (no " + (blueTeam ? "BLUE" : "RED") + " tag " + tagMin + "-" + tagMax + ")"; why = "LOST TAG / none in view"; }
        if (susanCmd != 0 || hand) lastCmd = susanCmd;
        boolean atLimit = false;
        if (LIMIT_ON && !hand) {   // optional: the auto aim respects the estimate limit; the human stick does not
            if (susanCmd > 0 && estDeg >= MAX_DEG) { susanCmd = 0; atLimit = true; }
            if (susanCmd < 0 && estDeg <= -MAX_DEG) { susanCmd = 0; atLimit = true; }
        }
        if (hand) why = "HAND OVERRIDE (pad 2 stick)";
        else if (susanCmd != 0) why = "";
        cr(susan, susanCmd);
        if (susan != null) estDeg += susanCmd * SUSAN_DEG_PER_S_AT_FULL * dt * (SUSAN_REVERSED ? -1 : 1);

        // ----- SIGN: controller 2 A held = up, let go = down (slow) -----
        if (gamepad2.a && !aWas) signDown = !signDown;   // A = switch: press once = down, press again = up
        aWas = gamepad2.a;
        double goal = signDown ? SIGN_DOWN : SIGN_UP;
        signPos += Range.clip(goal - signPos, -SIGN_SPEED * dt, SIGN_SPEED * dt);
        if (sign != null) sign.setPosition(signPos);   // A up, Y down, release = stop

        // ----- SCREEN -----
        telemetry.addData("Driving", fieldCentric ? "FIELD-centric" : "ROBOT-centric (press Share to switch)");
        telemetry.addData("Flywheel (R2)", "%s  power %.0f%%  %.0f RPM", fire ? "ON" : "off", launcherPower * 100, rpm);
        telemetry.addData("Angle (D-pad up/down)", "%.2f", ap);
        telemetry.addData("Intake+feed / ramp", "%.0f / %.0f", ip, rp);
        telemetry.addData("Lazy susan (pad 2 stick)", "%.2f  (stays 0.00 = pad 2 not assigned: Start+B)", s2);
        telemetry.addData("Limelight", limelight == null ? "NOT FOUND - no auto aim" : (llFailed ? "ERROR - turned off" : "ok"));
        telemetry.addData("Result", resultNull ? "NULL (no data)" : String.format("valid=%s  age %.0f ms  tags=%d  IDs: %s", valid, stale, fidCount, ids.length() == 0 ? "none" : ids));
        telemetry.addData("TEAM (pad 2 Y)", (blueTeam ? "BLUE" : "RED (IDs unconfirmed)") + "  tags " + (ANY_TAG ? "ANY" : tagMin + "-" + tagMax));
        telemetry.addData("AUTO AIM", aim);
        telemetry.addData("Susan stopped because", susanCmd == 0 ? (why.isEmpty() ? "-" : why) : "not stopped (moving)");
        telemetry.addData("Target", seen ? String.format("%s: %d tags in range, ID %d  tx %.1f  ty %.1f", USE_GROUP_AVERAGE ? "GROUP AVERAGE" : "LOCKED", inRange, id, tx, ty) : "none");
        telemetry.addData("LOCKED TAG", lockId < 0 ? "none yet (pad 2 R3 = release / pick again)" : "ID " + lockId + (seen ? " (visible)" : " (not visible)"));
        telemetry.addData("Susan power cmd", "%.2f  (direction %s, auto-flips %d, no-response %d)", susanCmd, trackSign > 0 ? "normal" : "FLIPPED", flips, noResp);
        telemetry.addData("Susan angle ESTIMATE (drifts)", "%.1f deg (limit %s)  %s  Share = centred now", estDeg, LIMIT_ON ? "+-" + (int) MAX_DEG : "OFF", atLimit ? "AT LIMIT" : "");
        double volts = 0;
        for (VoltageSensor vs : hardwareMap.voltageSensor) volts = Math.max(volts, vs.getVoltage());
        double amps = 0;
        for (DcMotorEx m : new DcMotorEx[]{lf, rf, lb, rb, intake, ramp, launcher}) if (m != null) amps += m.getCurrent(CurrentUnit.AMPS);
        peakWatts = Math.max(peakWatts, amps * volts);
        telemetry.addData("POWER now / PEAK", "%.0f W / %.0f W  (Share resets)", amps * volts, peakWatts);
        telemetry.addData("Battery", "%.1f V", volts);
        // ----- CONTROLS (scroll down on the Driver Hub) -----
        telemetry.addLine("==== CONTROLS: PAD 1 (PlayStation) ====");
        telemetry.addLine("L stick drive | R stick X turn | Share = field-centric ON + set front (also: susan centred) | Cross = slow");
        telemetry.addLine("L2 = intake + ramp | L1 = 2 feed servos | Square = intake + feed servos OUT");
        telemetry.addLine("Circle = ramp reverse | R2 = flywheel");
        telemetry.addLine("D-pad up/down (hold) = angle flap | D-pad left/right = flywheel power -/+ 5%");
        telemetry.addLine("==== PAD 2 (Xbox) ====");
        telemetry.addLine("L trigger / LB / X / B / D-pad / R trigger = same as pad 1");
        telemetry.addLine("R stick X = lazy susan by hand (beats auto aim) | A = sign down/up switch | Y = BLUE/RED tags | R3 (press right stick) = release tag lock");
        telemetry.addLine("AUTO AIM is always on: the susan turns itself toward AprilTags of your team (pad 2 Y = BLUE/RED). It flips direction by itself if it turns the wrong way");
    }

    @Override
    public void stop() {
        drive(0, 0, 0);
        pw(intake, 0); pw(ramp, 0); pw(launcher, 0);
        cr(feedL, 0); cr(feedR, 0); cr(susan, 0); idle(angleCr);
        try { if (limelight != null) limelight.stop(); } catch (Exception ignored) { }
    }

    // ===== helpers =====
    private void drive(double forward, double strafe, double rotate) {
        double a = forward + strafe + rotate, b = forward - strafe - rotate;
        double c = forward - strafe + rotate, d = forward + strafe - rotate;
        double max = Math.max(1.0, Math.max(Math.max(Math.abs(a), Math.abs(b)), Math.max(Math.abs(c), Math.abs(d))));
        pw(lf, a / max); pw(rf, b / max); pw(lb, c / max); pw(rb, d / max);
    }

    private static double dz(double v, double z) {
        double a = Math.abs(v);
        return a < z ? 0 : Math.signum(v) * (a - z) / (1 - z);
    }

    private static void pw(DcMotor m, double p) { if (m != null) m.setPower(p); }

    // Angle + sign: when idle the servo signal is switched OFF, so it cannot creep.
    private static void idle(CRServo s) {
        if (s == null) return;
        s.setPower(0);
        if (s instanceof CRServoImplEx) ((CRServoImplEx) s).setPwmDisable();
    }

    private static void hold(CRServo s, double p) {
        if (s == null) return;
        if (p == 0) { idle(s); return; }
        if (s instanceof CRServoImplEx) ((CRServoImplEx) s).setPwmEnable();
        s.setPower(p);
    }

    private static void cr(CRServo s, double p) { if (s != null) s.setPower(p); }

    private DcMotorEx motor(String name, DcMotorSimple.Direction d, DcMotor.ZeroPowerBehavior z) {
        DcMotorEx m = find(DcMotorEx.class, name);
        if (m != null) { m.setDirection(d); m.setZeroPowerBehavior(z); m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); }
        return m;
    }

    private <T> T find(Class<T> type, String name) {
        if (name == null || name.isEmpty()) return null;
        try {
            T d = hardwareMap.tryGet(type, name);
            if (d != null) return d;
        } catch (Exception ignored) { }
        missing.add(name);
        return null;
    }
}
