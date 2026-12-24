// Auto_Limelight_V16: aim with the Limelight, shoot the preloaded POLLEN into the raised CELL, then leave the wall.
// Uses the same configuration names as the Limelight TeleOp (no odometry pod, no extra sensors).
//
// START: back of the robot against the wall on your alliance's start spot, facing straight out into the field.
// Before START: controller 1 X = BLUE (default), B = RED.
//
// The robot aims by turning itself. The turret is not moved, so it must be centred before INIT.
//
// Every number marked SIM comes from the simulator only. Check it on the robot.
package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.FLOAT;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

@Autonomous(name = "Limelight_Auto_V16", group = "StarterBot", preselectTeleOp = "Limelight_V16")
public class Auto_Limelight_V16 extends LinearOpMode {
    static final boolean LIMELIGHT_UPSIDE_DOWN = false;
    static final double TICKS_PER_REV = 28.0;
    static final double SHOOT_RPM = 2575;          // SIM: from the start spot, 2550 to 2600 worked, 2525 and 2650 mostly missed
    static final double RPM_READY_TOL = 120.0;
    static final double FLYWHEEL_KP = 0.00045;     // same control as the TeleOp
    static final double AIM_TOL_DEG = 2.0, TURN_KP = 0.012, TURN_MIN = 0.09, TURN_MAX = 0.35;
    static final double AIM_TIMEOUT_S = 4.0;
    static final double NO_TAG_TURN_DEG = 28.0;    // SIM: turn this far toward the HIVE if no tag is seen
    static final double FEED_S = 7.0;
    static final double LEAVE_POWER = 0.35, LEAVE_S = 0.6;

    private DcMotorEx lf, rf, lb, rb, intake, ramp, launcher;
    private CRServo feedL, feedR;
    private IMU imu;
    private Limelight3A limelight;
    private boolean blue = true;

    @Override
    public void runOpMode() {
        lf = motor("left_front_drive", REVERSE); lb = motor("left_back_drive", REVERSE);
        rf = motor("right_front_drive", FORWARD); rb = motor("right_back_drive", FORWARD);
        intake = motor("intake", FORWARD); ramp = motor("ramp", REVERSE);
        launcher = motor("launcher", REVERSE);
        launcher.setZeroPowerBehavior(FLOAT);
        feedL = hardwareMap.get(CRServo.class, "left_intake_servo");
        feedR = hardwareMap.get(CRServo.class, "right_intake_servo");
        feedR.setDirection(REVERSE);
        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(50);
        limelight.start();
        limelight.pipelineSwitch(0);

        while (!isStarted() && !isStopRequested()) {
            if (gamepad1.x) blue = true;
            if (gamepad1.b) blue = false;
            telemetry.addData("ALLIANCE (X = blue, B = red)", blue ? "BLUE" : "RED");
            telemetry.addData("Tags seen", tagTx() < 999 ? "yes" : "no");
            telemetry.update();
        }
        waitForStart();
        imu.resetYaw();
        aim();
        shoot();
        leave();
        while (opModeIsActive()) idle();
    }

    // Middle of the target tags, in degrees to the right of the camera. 999 = no tag.
    private double tagTx() {
        LLResult res = limelight.getLatestResult();
        if (res == null || res.getStaleness() > 350) return 999;
        List<LLResultTypes.FiducialResult> tags = res.getFiducialResults();
        if (tags == null) return 999;
        double lo = 999, hi = -999;
        for (LLResultTypes.FiducialResult f : tags) {
            int id = f.getFiducialId();
            boolean mine = blue ? (id >= 42 && id <= 45) : (id >= 30 && id <= 33);
            if (!mine) continue;
            double tx = LIMELIGHT_UPSIDE_DOWN ? -f.getTargetXDegrees() : f.getTargetXDegrees();
            lo = Math.min(lo, tx);
            hi = Math.max(hi, tx);
        }
        return lo > 900 ? 999 : 0.5 * (lo + hi);
    }

    // Turn the whole robot until the tags are in the middle. Positive turn = turn right.
    private void aim() {
        ElapsedTime t = new ElapsedTime();
        ElapsedTime good = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < AIM_TIMEOUT_S) {
            flywheel();
            double tx = tagTx();
            double error = tx;
            if (tx > 900) {
                double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
                double want = blue ? -NO_TAG_TURN_DEG : NO_TAG_TURN_DEG;
                error = yaw - want;
            }
            if (Math.abs(error) <= AIM_TOL_DEG) {
                drive(0, 0);
                if (tx < 900 && good.seconds() > 0.3) break;
            } else {
                good.reset();
                double turn = Range.clip(TURN_KP * error, -TURN_MAX, TURN_MAX);
                if (Math.abs(turn) < TURN_MIN) turn = Math.signum(error) * TURN_MIN;
                drive(0, turn);
            }
            telemetry.addData("Aim", "tx %.1f", tx);
            telemetry.update();
        }
        drive(0, 0);
    }

    // Feed only while the flywheel is at speed.
    private void shoot() {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < FEED_S) {
            double rpm = flywheel();
            boolean ready = Math.abs(rpm - SHOOT_RPM) <= RPM_READY_TOL;
            double p = ready ? 1 : 0;
            intake.setPower(p);
            ramp.setPower(p);
            feedL.setPower(p);
            feedR.setPower(p);
            telemetry.addData("Shooting", "%.0f / %.0f RPM", rpm, SHOOT_RPM);
            telemetry.update();
        }
        intake.setPower(0); ramp.setPower(0); feedL.setPower(0); feedR.setPower(0);
        launcher.setPower(0);
    }

    private void leave() {
        if (!opModeIsActive()) return;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < LEAVE_S) drive(LEAVE_POWER, 0);
        drive(0, 0);
    }

    private double flywheel() {
        double rpm = Math.abs(launcher.getVelocity()) * 60.0 / TICKS_PER_REV;
        launcher.setPower(Range.clip(SHOOT_RPM / 6000.0 + FLYWHEEL_KP * (SHOOT_RPM - rpm), 0.25, 1.0));
        return rpm;
    }

    private void drive(double forward, double turn) {
        lf.setPower(forward + turn);
        lb.setPower(forward + turn);
        rf.setPower(forward - turn);
        rb.setPower(forward - turn);
    }

    private DcMotorEx motor(String name, DcMotor.Direction direction) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(direction);
        m.setZeroPowerBehavior(BRAKE);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        return m;
    }
}
