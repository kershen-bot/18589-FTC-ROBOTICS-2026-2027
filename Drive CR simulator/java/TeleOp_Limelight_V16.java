// Limelight_V16: the V15 TeleOp with one fix. The turret now learns which way it turns.
// It watches one tag while the turret moves and the robot is still. If the tag moves the wrong way,
// it swaps direction (after about 4 degrees), before the tags can leave the picture.
// V15 waited 2 s to find out, and by then the tags were gone. Everything else is the same as V15.
// Tested in the simulator only.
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
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

@TeleOp(name = "Limelight_V16", group = "StarterBot")
public class TeleOp_Limelight_V16 extends OpMode {
    static final String VERSION = "Limelight_V16 (AUTO-SHOOT + FEEDFORWARD + LEARNS TURRET DIRECTION)";

    // ===== NAMES (must match Configure Robot) =====
    static final String LF = "left_front_drive", RF = "right_front_drive", LB = "left_back_drive", RB = "right_back_drive";
    static final String INTAKE = "intake", RAMP = "ramp", LAUNCHER = "launcher";
    static final String FEED_L = "left_intake_servo", FEED_R = "right_intake_servo";
    static final String ANGLE = "feed_servo_1";
    static final String SUSAN = "lazy_susan_right";
    static final String SIGN = "celtics";
    static final String LIMELIGHT = "limelight";

    // ===== DIRECTIONS (flip if something runs backwards) =====
    static final DcMotorSimple.Direction LF_DIR = REVERSE, LB_DIR = REVERSE, RF_DIR = FORWARD, RB_DIR = FORWARD;
    static final DcMotorSimple.Direction INTAKE_DIR = FORWARD, RAMP_DIR = REVERSE, LAUNCHER_DIR = REVERSE;
    static final boolean FEED_LEFT_REVERSED = false, FEED_RIGHT_REVERSED = true;
    static final boolean ANGLE_REVERSED = false;
    static final boolean SUSAN_REVERSED = false;
    static final boolean LIMELIGHT_UPSIDE_DOWN = false;   // Set TRUE if 180 deg Orientation is NOT enabled in Limelight Web UI!

    // ===== SPEEDS / POSITIONS =====
    static final double INTAKE_POWER = 1.0, RAMP_POWER = 1.0, FEED_POWER = 1.0;
    static final double LAUNCHER_START_TRIM = 1.0, LAUNCHER_STEP = 0.05;
    static final double ANGLE_POWER = 1.0, SUSAN_POWER = 1.0;
    static final double SIGN_DOWN = 0.05, SIGN_UP = 0.8, SIGN_SPEED = 100.0;
    static final double TICKS_PER_REV = 28.0;
    static final double DEADZONE = 0.25, TURN_DEADZONE = 0.10, STRAIGHT_SNAP = 0.35, TURN_SCALE = 0.9, SLOW = 0.4, TRIGGER = 0.1;
    static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO = RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB = RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ===== BALLISTIC SOLVER (Fusion 360 + BIOBUZZ Hive 43.95 in) =====
    static final boolean AUTO_BALLISTICS = true;      // false = fixed RPM fallback scaled by D-pad trim
    static final boolean AUTO_SHOOT_ON_R2 = true;     // true = R2 auto-feeds when RPM & ON TARGET are both green
    static final double H_CAM_M = 0.245;              // Limelight lens height above floor (m)
    static final double H_TAG_M = 1.0065;             // BIOBUZZ underside AprilTag cluster height (m)
    static final double CAM_TILT_DEG = 28.0;          // Upward camera tilt (deg)
    static final double CAM_TO_GOAL_OFFSET_M = 0.17;  // Horizontal offset from camera lens to Hive Cell center (m)
    static final double H_MUZZLE_M = 0.405;           // Shooter exit height above floor (m)
    static final double H_GOAL_M = 1.24;              // Target entry height above Hive rim (m)
    static final double LAUNCH_ANGLE_DEG = 64.0;      // Fixed/calibrated launch angle from horizontal (deg)
    static final double FLYWHEEL_RADIUS_M = 0.038;    // 76 mm compliant wheel radius (m)
    static final double BALL_TRANSFER_EFF = 0.50;     // Single-wheel + fixed hood surface speed transfer
    static final double MOTOR_MAX_RPM = 6000.0;       // Bare motor free speed (28 ticks/rev)
    static final double FALLBACK_RPM = 2800.0;        // Used if no tag ty is currently visible
    static final double MIN_RPM = 1800.0, MAX_RPM = 5600.0;
    static final double FLYWHEEL_KP = 0.00045;        // Closed-loop RPM trim gain
    static final double RPM_READY_TOL = 120.0;        // Allowed RPM error to auto-feed
    static final double SHOOT_TX_TOL_DEG = 2.0;       // Allowed turret tx error to auto-feed

    // ===== LIMELIGHT AUTO AIM =====
    static final boolean AUTO_AIM = true;
    static final int    PIPELINE = 0;
    static final int    BLUE_MIN = 38, BLUE_MAX = 45;
    static final int    RED_MIN = 30, RED_MAX = 37;
    static final boolean START_BLUE = false;
    static final double AIM_OFFSET_DEG = 0.0;
    static final double LOST_GRACE_S = 0.20, COAST_SCALE = 0.4, SINGLE_HOLD_S = 0.20;
    static final double TX_SMOOTH = 0.7, TY_SMOOTH = 0.5;
    static final boolean ANY_TAG = false;
    static final double LOCK_LOST_S = 0.50;
    static final boolean LIMIT_ON = false;
    static final double MAX_DEG = 30.0, SUSAN_DEG_PER_S_AT_FULL = 90.0;
    static final double TRACK_KP = 0.045, TRACK_KD = 0.0025, TRACK_MAX = 0.65, TRACK_MIN = 0.16;
    static final double FF_TURN_GAIN = 0.55;          // Turret feedforward counter-rotation from Pad 1 right stick + IMU
    static final boolean TRACK_REVERSED = false;
    static final double DEADBAND_DEG = 1.5, HOLD_DEG = 0.8;
    static final double MAX_STALE_MS = 350;
    static final double CHECK_S = 2.0, PROGRESS_DEG = 0.5, CONFIRM_DEG = 2.0, NO_RESP_PAUSE_S = 0.4;
    static final int    POLL_HZ = 50;
    static final double LEARN_DEG = 4.0;              // V16: tag movement needed to decide the turret direction

    private DcMotorEx lf, rf, lb, rb, intake, ramp, launcher;
    private CRServo feedL, feedR, susan, angleCr;
    private Servo sign;
    private IMU imu;
    private Limelight3A limelight;
    private String llErr = "";
    private double lastPipeReqT = -99;
    private int lockCell = -1, cellTagCount = 0;
    private double cellSeenT = -99, multiSeenT = -99;
    private final int[] cellOuter1 = {-1, -1, -1, -1, -1};
    private final int[] cellInner1 = {-1, -1, -1, -1, -1};
    private final int[] cellInner2 = {-1, -1, -1, -1, -1};
    private final int[] cellOuter2 = {-1, -1, -1, -1, -1};
    private String aimMode = "none";
    private boolean holdingSingle = false;
    private boolean aiming = false, watching = false, dirConfirmed = false, onTarget = false;
    private double watchT = 0, watchTx = 0, pauseUntil = 0, trackSign = TRACK_REVERSED ? -1 : 1;
    private int flips = 0, noResp = 0;
    private boolean r3Was = false;
    private int dirTagId = -1;                                                     // V16
    private double dirTagTx = 0, dirEvidence = 0, sentCmd = 0, cmdSignT = 0;       // V16
    private boolean blueTeam = START_BLUE, yWas = false, hadTag = false;
    private int tagMin = START_BLUE ? BLUE_MIN : RED_MIN, tagMax = START_BLUE ? BLUE_MAX : RED_MAX;
    private double txF = 0, tyF = 0, prevTx = 0, lastSeenT = -99, lastCmd = 0;
    private double estDeg = 0, prevYawRad = 0;
    private boolean hasPrevYaw = false;
    private final List<String> missing = new ArrayList<>();
    private double rpmTrim = LAUNCHER_START_TRIM, targetRpm = FALLBACK_RPM, estDistM = 1.5, estBallSpeed = 5.0;
    private double signPos = SIGN_UP, peakWatts = 0;
    private boolean fieldCentric = false;
    private boolean leftWas, rightWas, aWas, signDown;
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
        if (susan != null) {
            if (SUSAN_REVERSED) susan.setDirection(REVERSE);
            if (susan instanceof CRServoImplEx) ((CRServoImplEx) susan).setPwmEnable();
        }
        angleCr = find(CRServo.class, ANGLE);
        if (angleCr != null && ANGLE_REVERSED) angleCr.setDirection(REVERSE);
        try {
            limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT);
            limelight.setPollRateHz(POLL_HZ);
            limelight.start();
            limelight.pipelineSwitch(PIPELINE);
        } catch (Exception e) { limelight = null; missing.add(LIMELIGHT); }
        sign = find(Servo.class, SIGN);
        if (sign != null) sign.setPosition(signPos);
        idle(angleCr);
        cr(feedL, 0); cr(feedR, 0); cr(susan, 0);
        telemetry.addLine(VERSION);
        if (!missing.isEmpty()) telemetry.addData("NOT IN CONFIG", missing.toString());
    }

    @Override
    public void start() {
        lastT = getRuntime();
        if (limelight != null) {
            try { limelight.pipelineSwitch(PIPELINE); lastPipeReqT = lastT; } catch (Exception ignored) { }
        }
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double dt = Math.min(Math.max(now - lastT, 0.001), 0.1);
        lastT = now;
        telemetry.addLine(VERSION);
        if (!missing.isEmpty()) telemetry.addData("NOT IN CONFIG", missing.toString());

        // ----- DRIVE (controller 1) -----
        double scale = gamepad1.a ? SLOW : 1.0;
        double fy = -dz(gamepad1.left_stick_y, DEADZONE), sx = dz(gamepad1.left_stick_x, DEADZONE);
        if (Math.abs(fy) > 0.3 && Math.abs(sx) < STRAIGHT_SNAP) sx = 0;
        if (gamepad1.back) { peakWatts = 0; if (imu != null) imu.resetYaw(); fieldCentric = true; estDeg = 0; hasPrevYaw = false; }
        double yawRad = imu != null ? imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS) : 0.0;
        double imuYawRateDeg = 0.0;
        if (imu != null) {
            if (hasPrevYaw) {
                double dYaw = Math.atan2(Math.sin(yawRad - prevYawRad), Math.cos(yawRad - prevYawRad));
                imuYawRateDeg = Math.toDegrees(dYaw) / dt;
            }
            prevYawRad = yawRad;
            hasPrevYaw = true;
        }
        if (imu != null && fieldCentric) {
            double x2 = sx * Math.cos(-yawRad) - fy * Math.sin(-yawRad);
            double y2 = sx * Math.sin(-yawRad) + fy * Math.cos(-yawRad);
            sx = x2; fy = y2;
        }
        double rx = dz(gamepad1.right_stick_x, TURN_DEADZONE);
        double t = (0.5 * rx + 0.5 * Math.signum(rx) * rx * rx) * TURN_SCALE * scale;
        drive(fy * scale * (1.0 - 0.4 * Math.abs(t)), sx * scale, t);

        // ----- LAZY SUSAN: controller 2 stick overrides. Otherwise OUTER 2 LOCK + INNER 2 AIM + TURN FEEDFORWARD -----
        if (gamepad2.y && !yWas) {
            blueTeam = !blueTeam;
            tagMin = blueTeam ? BLUE_MIN : RED_MIN;
            tagMax = blueTeam ? BLUE_MAX : RED_MAX;
            clearLock();
        }
        yWas = gamepad2.y;
        if (gamepad2.right_stick_button && !r3Was) clearLock();
        r3Was = gamepad2.right_stick_button;
        double s2 = gamepad2.right_stick_x;
        boolean resultNull = true, valid = false, seen = false;
        int fidCount = 0, inRange = 0, pipeIdx = -1;
        double tx = 0, ty = 0, stale = -1;
        StringBuilder ids = new StringBuilder();
        cellTagCount = 0;
        holdingSingle = false;
        if (limelight != null) {
            try {
                LLResult res = limelight.getLatestResult();
                llErr = "";
                if (res != null) {
                    resultNull = false;
                    valid = res.isValid();
                    stale = res.getStaleness();
                    pipeIdx = res.getPipelineIndex();
                    if (pipeIdx != PIPELINE && now - lastPipeReqT > 1.0) {
                        limelight.pipelineSwitch(PIPELINE);
                        lastPipeReqT = now;
                    }
                    List<LLResultTypes.FiducialResult> tags = res.getFiducialResults();
                    if (tags != null) {
                        fidCount = tags.size();
                        List<LLResultTypes.FiducialResult> ok = new ArrayList<>();
                        for (LLResultTypes.FiducialResult f : tags) {
                            ids.append(ids.length() == 0 ? "" : ",").append(f.getFiducialId());
                            if (ANY_TAG || (f.getFiducialId() >= tagMin && f.getFiducialId() <= tagMax)) ok.add(f);
                        }
                        inRange = ok.size();
                        learnTurretDirection(ok, now, stale,
                                Math.abs(rx) <= 0.10 && Math.abs(fy) <= 0.05 && Math.abs(sx) <= 0.05 && Math.abs(imuYawRateDeg) <= 4.0);
                        if (stale < MAX_STALE_MS && !ok.isEmpty()) {
                            double[] target = computeInnerOuterTarget(ok, now);
                            if (target != null) {
                                seen = true;
                                tx = target[0] + AIM_OFFSET_DEG;
                                ty = target[1];
                            }
                        }
                    }
                }
            } catch (Exception e) {
                llErr = e.getClass().getSimpleName();
                seen = false;
            }
        }
        double txRate = 0;
        if (seen) {
            if (!hadTag || (tx * txF < 0)) { txF = tx; tyF = ty; }
            else { txF += TX_SMOOTH * (tx - txF); tyF += TY_SMOOTH * (ty - tyF); }
            txRate = hadTag ? (txF - prevTx) / dt : 0;
            prevTx = txF;
            hadTag = true;
            tx = txF;
            ty = tyF;
            lastSeenT = now;
        } else if (now - lastSeenT > LOST_GRACE_S) {
            hadTag = false;
        }

        // Compute chassis-turn feedforward for turret so robot rotation doesn't drag turret off-target
        double ffTurn = (imu != null && Math.abs(imuYawRateDeg) > 4.0)
                ? Range.clip(imuYawRateDeg / SUSAN_DEG_PER_S_AT_FULL, -0.45, 0.45) * FF_TURN_GAIN * trackSign
                : -t * FF_TURN_GAIN * trackSign;

        double susanCmd = 0;
        String aim, why = "";
        boolean hand = Math.abs(s2) > 0.15;
        boolean chassisTurning = Math.abs(rx) > 0.10;
        onTarget = false;
        if (hand) {
            susanCmd = s2 * SUSAN_POWER;
            aim = "BY HAND (pad 2 stick)";
            aiming = false; watching = false; flips = 0; pauseUntil = 0;
        } else if (!AUTO_AIM) {
            aim = "auto aim OFF";
            why = "AUTO_AIM is false";
        } else if (now < pauseUntil) {
            aim = "WATCHDOG pause (tx not shrinking: camera on susan?)";
            why = "WATCHDOG";
            watching = false;
        } else if (seen) {
            double a2 = Math.abs(tx);
            if (a2 <= SHOOT_TX_TOL_DEG) onTarget = true;
            if (a2 > DEADBAND_DEG || (aiming && a2 > HOLD_DEG)) {
                aiming = true;
                double raw = TRACK_KP * tx + TRACK_KD * txRate;
                if (raw * tx <= 0) raw = 0;
                else if (Math.abs(raw) < TRACK_MIN) raw = Math.signum(tx) * TRACK_MIN;
                double p = Range.clip(raw, -TRACK_MAX, TRACK_MAX);
                susanCmd = Range.clip(p * trackSign + ffTurn, -0.85, 0.85);
                aim = dirConfirmed ? "AIMING (" + aimMode + ")" : "AIMING (checking dir)";
                if (chassisTurning) {
                    watching = false;
                } else if (!watching) {
                    watching = true; watchT = now; watchTx = a2;
                } else {
                    if (a2 <= watchTx - CONFIRM_DEG) dirConfirmed = true;
                    if (now - watchT >= CHECK_S) {
                        if (a2 < watchTx - PROGRESS_DEG) {
                            watchT = now; watchTx = a2;
                        } else if (!dirConfirmed && a2 > watchTx + PROGRESS_DEG && flips < 2) {
                            trackSign = -trackSign; flips++; watchT = now; watchTx = a2;
                            aim = "AIMING (flipped direction)"; susanCmd = -susanCmd;
                        } else if (a2 > 4.0) {
                            pauseUntil = now + NO_RESP_PAUSE_S; watching = false; noResp++;
                            susanCmd = 0; aim = "WATCHDOG pause"; why = "WATCHDOG";
                        } else {
                            watchT = now; watchTx = a2;
                        }
                    }
                }
            } else {
                aiming = false; watching = false; flips = 0; dirConfirmed = true; onTarget = true;
                susanCmd = Range.clip(ffTurn, -0.5, 0.5);
                aim = "ON TARGET (" + aimMode + ")";
                why = "IN DEADBAND (tx " + String.format("%.1f", tx) + " deg)";
            }
        } else if (holdingSingle) {
            susanCmd = Range.clip(ffTurn, -0.4, 0.4);
            aim = "holding steady (waiting for pair)";
            why = "SINGLE TAG FLICKER HOLD";
        } else if (aiming && Math.abs(txF) > 5.0 && now - lastSeenT <= LOST_GRACE_S) {
            susanCmd = Range.clip(lastCmd * COAST_SCALE + ffTurn, -0.7, 0.7);
            aim = "tag lost - gentle coast";
        } else {
            aiming = false; watching = false; flips = 0;
            aim = "searching (no " + (blueTeam ? "BLUE" : "RED") + " tag " + tagMin + "-" + tagMax + ")";
            why = (!resultNull && stale >= MAX_STALE_MS) ? "STALE DATA (" + (int) stale + " ms)" : "LOST TAG / none in view";
        }
        if (susanCmd != 0 || hand) lastCmd = susanCmd;
        boolean atLimit = false;
        if (LIMIT_ON && !hand) {
            if (susanCmd > 0 && estDeg >= MAX_DEG) { susanCmd = 0; atLimit = true; }
            if (susanCmd < 0 && estDeg <= -MAX_DEG) { susanCmd = 0; atLimit = true; }
        }
        if (hand) why = "HAND OVERRIDE (pad 2 stick)";
        else if (susanCmd != 0) why = "";
        cr(susan, susanCmd);
        if (Math.signum(susanCmd) != Math.signum(sentCmd)) cmdSignT = now;           // V16
        sentCmd = susanCmd;                                                          // V16
        if (susan != null) estDeg += susanCmd * SUSAN_DEG_PER_S_AT_FULL * dt * (SUSAN_REVERSED ? -1 : 1);

        // ----- BALLISTIC FLYWHEEL + AUTO-FEED GATE -----
        boolean l = gamepad1.dpad_left || gamepad2.dpad_left, r = gamepad1.dpad_right || gamepad2.dpad_right;
        if (r && !rightWas) rpmTrim = Range.clip(rpmTrim + LAUNCHER_STEP, 0.5, 1.35);
        if (l && !leftWas) rpmTrim = Range.clip(rpmTrim - LAUNCHER_STEP, 0.5, 1.35);
        leftWas = l; rightWas = r;

        if (AUTO_BALLISTICS && (seen || (now - lastSeenT < 0.8))) {
            estDistM = distanceFromTy(tyF);
            targetRpm = solveBallisticRpm(estDistM, rpmTrim);
        } else if (!AUTO_BALLISTICS) {
            targetRpm = Range.clip(FALLBACK_RPM * rpmTrim, MIN_RPM, MAX_RPM);
        }

        boolean fire = gamepad1.right_trigger > TRIGGER || gamepad2.right_trigger > TRIGGER;
        double rpm = launcher == null ? 0 : Math.abs(launcher.getVelocity()) * 60.0 / TICKS_PER_REV;
        double launcherCmd = 0.0;
        if (fire) {
            double ff = targetRpm / MOTOR_MAX_RPM;
            double pid = FLYWHEEL_KP * (targetRpm - rpm);
            launcherCmd = Range.clip(ff + pid, 0.25, 1.0);
        }
        pw(launcher, launcherCmd);
        boolean rpmReady = fire && (Math.abs(rpm - targetRpm) <= RPM_READY_TOL);
        boolean autoFeedReady = AUTO_SHOOT_ON_R2 && fire && rpmReady && (onTarget || !AUTO_AIM);

        // ----- INTAKE + 2 FEED SERVOS + RAMP (manual L1/L2 always works; R2 auto-feeds when ready) -----
        boolean in = gamepad1.left_trigger > TRIGGER || gamepad2.left_trigger > TRIGGER;
        boolean out = gamepad1.x || gamepad2.x;
        double ip = out ? -1 : (in ? 1 : 0);
        pw(intake, ip * INTAKE_POWER);

        boolean manualFeed = gamepad1.left_bumper || gamepad2.left_bumper;
        boolean feedActive = manualFeed || autoFeedReady;
        double fp = out ? -1 : (feedActive ? 1 : 0);
        cr(feedL, fp * FEED_POWER);
        cr(feedR, fp * FEED_POWER);

        boolean rampForward = (!out && (in || autoFeedReady));
        double rp = (gamepad1.b || gamepad2.b) ? -1 : (rampForward ? 1 : 0);
        pw(ramp, rp * RAMP_POWER);

        // ----- ANGLE: hold D-pad up/down (either controller) -----
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up, down = gamepad1.dpad_down || gamepad2.dpad_down;
        double ap = ((up ? 1 : 0) - (down ? 1 : 0)) * ANGLE_POWER;
        hold(angleCr, ap);

        // ----- SIGN: controller 2 A toggles down/up -----
        if (gamepad2.a && !aWas) signDown = !signDown;
        aWas = gamepad2.a;
        double goal = signDown ? SIGN_DOWN : SIGN_UP;
        signPos += Range.clip(goal - signPos, -SIGN_SPEED * dt, SIGN_SPEED * dt);
        if (sign != null) sign.setPosition(signPos);

        // ----- SCREEN -----
        telemetry.addData("Driving", fieldCentric ? "FIELD-centric" : "ROBOT-centric (Share = ON)");
        telemetry.addData("Ballistics", "dist %.2fm (%.0fin)  ball %.2fm/s  trim %.0f%%", estDistM, estDistM / 0.0254, estBallSpeed, rpmTrim * 100);
        telemetry.addData("Flywheel (R2)", "%s  %.0f / %.0f RPM  %s  autoFeed=%s",
                fire ? "ON" : "off", rpm, targetRpm, rpmReady ? "READY" : "spooling", autoFeedReady ? "FIRING" : "hold");
        telemetry.addData("Angle (D-pad up/down)", "%.2f", ap);
        telemetry.addData("Intake+feed / ramp", "%.0f / %.0f (feed %.0f)", ip, rp, fp);
        telemetry.addData("Lazy susan (pad 2 stick)", "%.2f", s2);
        telemetry.addData("Limelight", limelight == null ? "NOT FOUND" : (llErr.isEmpty() ? "ok (pipe " + pipeIdx + ")" : "ERROR: " + llErr));
        telemetry.addData("Result", resultNull ? "NULL" : String.format("valid=%s age=%.0fms tags=%d inRange=%d IDs:%s", valid, stale, fidCount, inRange, ids.length() == 0 ? "none" : ids));
        telemetry.addData("TEAM (pad 2 Y)", (blueTeam ? "BLUE" : "RED") + "  tags " + (ANY_TAG ? "ANY" : tagMin + "-" + tagMax));
        telemetry.addData("AUTO AIM", aim);
        telemetry.addData("Susan stopped because", susanCmd == 0 ? (why.isEmpty() ? "-" : why) : "moving");
        telemetry.addData("Target", seen ? String.format("%s (%d/4 tags, %s)  tx %.1f  ty %.1f", cellName(lockCell), cellTagCount, aimMode, tx, ty) : "none");
        telemetry.addData("LOCKED BASKET", lockCell < 0 ? "none yet (pad 2 R3 = unlock)" : cellName(lockCell));
        telemetry.addData("Susan power cmd", "%.2f  (dir %s%s, flips %d, no-resp %d)", susanCmd, trackSign > 0 ? "normal" : "FLIPPED", dirConfirmed ? " OK" : "?", flips, noResp);
        telemetry.addData("Susan angle ESTIMATE", "%.1f deg (limit %s) %s", estDeg, LIMIT_ON ? "+-" + (int) MAX_DEG : "OFF", atLimit ? "AT LIMIT" : "");
        double volts = 0;
        for (VoltageSensor vs : hardwareMap.voltageSensor) volts = Math.max(volts, vs.getVoltage());
        double amps = 0;
        for (DcMotorEx m : new DcMotorEx[]{lf, rf, lb, rb, intake, ramp, launcher}) if (m != null) amps += m.getCurrent(CurrentUnit.AMPS);
        peakWatts = Math.max(peakWatts, amps * volts);
        telemetry.addData("POWER now / PEAK", "%.0f W / %.0f W  Battery %.1f V", amps * volts, peakWatts, volts);
    }

    @Override
    public void stop() {
        drive(0, 0, 0);
        pw(intake, 0); pw(ramp, 0); pw(launcher, 0);
        cr(feedL, 0); cr(feedR, 0); cr(susan, 0); idle(angleCr);
        try { if (limelight != null) limelight.stop(); } catch (Exception ignored) { }
    }

    // ===== V16: which way does the turret turn? =====
    // trackSign = +1 means positive power brings a tag on the right back to the middle (tx goes down).
    private void learnTurretDirection(List<LLResultTypes.FiducialResult> ok, double now, double stale, boolean still) {
        LLResultTypes.FiducialResult f = findById(ok, dirTagId);
        boolean same = f != null;
        if (f == null && !ok.isEmpty()) f = ok.get(0);
        if (!still) dirEvidence = 0;
        if (same && still && stale < MAX_STALE_MS && Math.abs(sentCmd) > 0.05 && now - cmdSignT > 0.08) {
            dirEvidence += (txVal(f) - dirTagTx) * Math.signum(sentCmd);
            if (Math.abs(dirEvidence) >= LEARN_DEG) {
                trackSign = dirEvidence < 0 ? 1 : -1;
                dirConfirmed = true;
                dirEvidence = 0;
            }
        }
        dirTagId = f == null ? -1 : f.getFiducialId();
        dirTagTx = f == null ? 0 : txVal(f);
    }

    // ===== ballistic solver =====
    private double distanceFromTy(double tyDeg) {
        double angleRad = Math.toRadians(CAM_TILT_DEG + tyDeg);
        if (angleRad < Math.toRadians(5.0)) return 3.5;
        double dCam = (H_TAG_M - H_CAM_M) / Math.tan(angleRad);
        return Range.clip(dCam + CAM_TO_GOAL_OFFSET_M, 0.6, 4.2);
    }

    private double solveBallisticRpm(double distanceM, double trim) {
        double theta = Math.toRadians(LAUNCH_ANGLE_DEG);
        double dz = H_GOAL_M - H_MUZZLE_M;
        double denom = distanceM * Math.tan(theta) - dz;
        if (denom <= 0.05) return Range.clip(FALLBACK_RPM * trim, MIN_RPM, MAX_RPM);
        double v0 = Math.sqrt((9.81 * distanceM * distanceM) / (2.0 * Math.pow(Math.cos(theta), 2) * denom));
        estBallSpeed = v0;
        double vWheel = v0 / BALL_TRANSFER_EFF;
        double rpm = (vWheel / (2.0 * Math.PI * FLYWHEEL_RADIUS_M)) * 60.0 * trim;
        return Range.clip(rpm, MIN_RPM, MAX_RPM);
    }

    // ===== targeting helpers =====
    private void clearLock() {
        lockCell = -1; cellTagCount = 0; cellSeenT = -99; multiSeenT = -99;
        aimMode = "none"; holdingSingle = false;
        hadTag = false; watching = false; flips = 0; pauseUntil = 0;
    }

    private static int cellOf(int tagId) {
        if (tagId >= 30 && tagId <= 45) return (tagId - 30) / 4;
        return 4;
    }

    private static String cellName(int cell) {
        switch (cell) {
            case 0: return "RED Far (30-33)";
            case 1: return "RED Aud (34-37)";
            case 2: return "BLUE Aud (38-41)";
            case 3: return "BLUE Far (42-45)";
            case 4: return "OTHER tag";
            default: return "none";
        }
    }

    private double[] computeInnerOuterTarget(List<LLResultTypes.FiducialResult> ok, double now) {
        List<List<LLResultTypes.FiducialResult>> byCell = new ArrayList<>(5);
        for (int c = 0; c < 5; c++) byCell.add(new ArrayList<LLResultTypes.FiducialResult>());
        for (LLResultTypes.FiducialResult f : ok) byCell.get(cellOf(f.getFiducialId())).add(f);

        Comparator<LLResultTypes.FiducialResult> byTx = new Comparator<LLResultTypes.FiducialResult>() {
            @Override
            public int compare(LLResultTypes.FiducialResult a, LLResultTypes.FiducialResult b) {
                return Double.compare(txVal(a), txVal(b));
            }
        };
        boolean hasMulti = false;
        for (int c = 0; c < 5; c++) {
            List<LLResultTypes.FiducialResult> list = byCell.get(c);
            if (!list.isEmpty()) {
                Collections.sort(list, byTx);
                if (list.size() >= 2) hasMulti = true;
            }
        }

        if (lockCell >= 0 && !byCell.get(lockCell).isEmpty()) {
            cellSeenT = now;
        } else if (lockCell < 0 || now - cellSeenT > LOCK_LOST_S) {
            int best = -1;
            double bestAbs = 1e9;
            for (int c = 0; c < 5; c++) {
                List<LLResultTypes.FiducialResult> list = byCell.get(c);
                if (list.isEmpty()) continue;
                if (hasMulti && list.size() < 2) continue;
                double mid = 0.5 * (txVal(list.get(0)) + txVal(list.get(list.size() - 1)));
                if (Math.abs(mid) < bestAbs) { bestAbs = Math.abs(mid); best = c; }
            }
            if (best < 0) return null;
            if (best != lockCell) { watching = false; flips = 0; hadTag = false; multiSeenT = -99; }
            lockCell = best;
            cellSeenT = now;
        }

        if (lockCell < 0 || byCell.get(lockCell).isEmpty()) return null;
        List<LLResultTypes.FiducialResult> list = byCell.get(lockCell);
        int n = list.size();
        cellTagCount = n;

        double avgY = 0;
        for (LLResultTypes.FiducialResult f : list) avgY += tyVal(f);
        avgY /= n;

        if (n >= 4) {
            multiSeenT = now;
            LLResultTypes.FiducialResult outL = list.get(0);
            LLResultTypes.FiducialResult inL = list.get(n / 2 - 1);
            LLResultTypes.FiducialResult inR = list.get(n / 2);
            LLResultTypes.FiducialResult outR = list.get(n - 1);
            cellOuter1[lockCell] = outL.getFiducialId();
            cellInner1[lockCell] = inL.getFiducialId();
            cellInner2[lockCell] = inR.getFiducialId();
            cellOuter2[lockCell] = outR.getFiducialId();
            aimMode = "INNER 2 (" + cellInner1[lockCell] + "," + cellInner2[lockCell] + ")";
            return new double[]{ 0.5 * (txVal(inL) + txVal(inR)), avgY };
        }

        if (n >= 2) {
            multiSeenT = now;
            LLResultTypes.FiducialResult in1 = findById(list, cellInner1[lockCell]);
            LLResultTypes.FiducialResult in2 = findById(list, cellInner2[lockCell]);
            if (in1 != null && in2 != null) {
                aimMode = "INNER 2 (" + in1.getFiducialId() + "," + in2.getFiducialId() + ")";
                return new double[]{ 0.5 * (txVal(in1) + txVal(in2)), avgY };
            }
            LLResultTypes.FiducialResult out1 = findById(list, cellOuter1[lockCell]);
            LLResultTypes.FiducialResult out2 = findById(list, cellOuter2[lockCell]);
            if (out1 != null && out2 != null) {
                aimMode = "OUTER 2 (" + out1.getFiducialId() + "," + out2.getFiducialId() + ")";
                return new double[]{ 0.5 * (txVal(out1) + txVal(out2)), avgY };
            }
            aimMode = "SPAN (" + n + " tags)";
            return new double[]{ 0.5 * (txVal(list.get(0)) + txVal(list.get(n - 1))), avgY };
        }

        if (now - multiSeenT <= SINGLE_HOLD_S) {
            holdingSingle = true;
            aimMode = "HOLD (1 tag)";
            return null;
        }
        LLResultTypes.FiducialResult single = list.get(0);
        aimMode = "SINGLE (" + single.getFiducialId() + ")";
        return new double[]{ txVal(single), tyVal(single) };
    }

    private static double txVal(LLResultTypes.FiducialResult f) {
        return LIMELIGHT_UPSIDE_DOWN ? -f.getTargetXDegrees() : f.getTargetXDegrees();
    }

    private static double tyVal(LLResultTypes.FiducialResult f) {
        return LIMELIGHT_UPSIDE_DOWN ? -f.getTargetYDegrees() : f.getTargetYDegrees();
    }

    private static LLResultTypes.FiducialResult findById(List<LLResultTypes.FiducialResult> list, int id) {
        if (id < 0) return null;
        for (LLResultTypes.FiducialResult f : list) if (f.getFiducialId() == id) return f;
        return null;
    }

    // ===== motor / servo helpers =====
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
