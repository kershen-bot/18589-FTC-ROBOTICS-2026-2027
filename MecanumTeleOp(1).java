package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import java.util.List;

/**
 * Mecanum TeleOp with medium stick sensitivity and live RPM / power telemetry.
 *
 * CONTROLS (gamepad1)
 *   Left stick Y   -> forward / back
 *   Left stick X   -> strafe left / right
 *   Right stick X  -> rotate
 *   Left trigger   -> Ramp motor (squeeze harder = faster)
 *
 * ROBOT CONFIGURATION (Driver Station -> Configure Robot)
 *   Motor name (code)   Position      Hub             Port
 *   -----------------   -----------   -------------   ----
 *   frontLeft           front left    Control Hub     0
 *   backLeft            back left     Control Hub     1   (port not specified - assumed 1)
 *   frontRight          front right   Expansion Hub   0
 *   backRight           back right    Expansion Hub   1
 *   Ramp                ramp          Control Hub     2
 *
 *   Odometry cable: UART on the Control Hub. This OpMode does not read it.
 *
 * If your config uses different motor names, change the four NAME constants below.
 */
@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {

    // ---- Names exactly as they appear in the Robot Configuration ----
    private static final String FRONT_LEFT_NAME  = "frontLeft";
    private static final String BACK_LEFT_NAME   = "backLeft";
    private static final String FRONT_RIGHT_NAME = "frontRight";
    private static final String BACK_RIGHT_NAME  = "backRight";
    private static final String RAMP_NAME        = "Ramp";   // Control Hub motor port 2

    // ---- Ramp: flip to REVERSE if it spins the wrong way ----
    private static final DcMotorSimple.Direction RAMP_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ---- Wheel directions: flip a side if the robot drives backwards / spins wrong ----
    private static final DcMotorSimple.Direction LEFT_DIRECTION  = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // ---- Stick sensitivity ----
    // Ignore tiny stick drift around the center.
    private static final double DEADZONE = 0.05;
    // Response curve blend: 0.0 = linear (high sensitivity), 0.5 = MEDIUM, 1.0 = full cubic (low).
    // Medium gives fine control near center while still reaching full power at full deflection.
    private static final double EXPO = 0.5;

    // Used for RPM only if the motor type in the config has no ticks-per-rev set.
    // 537.7 = goBILDA 5203 series 312 RPM (19.2:1). Other common values: 384.5 (435 RPM), 145.1 (1150 RPM).
    private static final double FALLBACK_TICKS_PER_REV = 537.7;

    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx ramp;

    @Override
    public void runOpMode() {
        frontLeft  = hardwareMap.get(DcMotorEx.class, FRONT_LEFT_NAME);
        backLeft   = hardwareMap.get(DcMotorEx.class, BACK_LEFT_NAME);
        frontRight = hardwareMap.get(DcMotorEx.class, FRONT_RIGHT_NAME);
        backRight  = hardwareMap.get(DcMotorEx.class, BACK_RIGHT_NAME);
        ramp       = hardwareMap.get(DcMotorEx.class, RAMP_NAME);

        frontLeft.setDirection(LEFT_DIRECTION);
        backLeft.setDirection(LEFT_DIRECTION);
        frontRight.setDirection(RIGHT_DIRECTION);
        backRight.setDirection(RIGHT_DIRECTION);
        ramp.setDirection(RAMP_DIRECTION);

        for (DcMotorEx m : new DcMotorEx[]{frontLeft, backLeft, frontRight, backRight, ramp}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            // Drive on raw power; encoders are only used to read velocity for RPM.
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Read each hub's sensor data once per loop instead of once per call.
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("Mecanum TeleOp ready - press START");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            for (LynxModule hub : hubs) {
                hub.clearBulkCache();
            }

            // ---- Read and shape the sticks ----
            double axial   = shape(-gamepad1.left_stick_y);  // forward is negative on the stick
            double lateral = shape(gamepad1.left_stick_x);   // strafe
            double yaw     = shape(gamepad1.right_stick_x);  // rotate

            // ---- Mecanum mixing ----
            double fl = axial + lateral + yaw;
            double fr = axial - lateral - yaw;
            double bl = axial - lateral + yaw;
            double br = axial + lateral - yaw;

            // Keep the ratios between wheels if any value would exceed full power.
            double max = Math.max(1.0,
                    Math.max(Math.max(Math.abs(fl), Math.abs(fr)),
                             Math.max(Math.abs(bl), Math.abs(br))));

            frontLeft.setPower(fl / max);
            frontRight.setPower(fr / max);
            backLeft.setPower(bl / max);
            backRight.setPower(br / max);

            // ---- Ramp: left trigger (0 = off, fully pressed = full power) ----
            double rampPower = gamepad1.left_trigger;
            if (rampPower < DEADZONE) {
                rampPower = 0.0;
            }
            ramp.setPower(rampPower);

            // ---- Telemetry ----
            telemetry.addData("Sticks", "fwd %+.2f  strafe %+.2f  turn %+.2f", axial, lateral, yaw);
            addMotorTelemetry("Front Left  (CH 0)", frontLeft);
            addMotorTelemetry("Front Right (EH 0)", frontRight);
            addMotorTelemetry("Back Left   (CH 1)", backLeft);
            addMotorTelemetry("Back Right  (EH 1)", backRight);
            addMotorTelemetry("Ramp        (CH 2)", ramp);
            telemetry.update();
        }

        // Make sure nothing keeps spinning if the OpMode is stopped.
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
        ramp.setPower(0);
    }

    /** Deadzone + medium response curve. Keeps the sign, maps [DEADZONE..1] onto [0..1]. */
    private static double shape(double raw) {
        double magnitude = Math.abs(raw);
        if (magnitude < DEADZONE) {
            return 0.0;
        }
        double scaled = (magnitude - DEADZONE) / (1.0 - DEADZONE);
        double curved = EXPO * scaled * scaled * scaled + (1.0 - EXPO) * scaled;
        return Math.copySign(curved, raw);
    }

    /** Shows commanded power and measured wheel RPM for one motor. */
    private void addMotorTelemetry(String label, DcMotorEx motor) {
        double ticksPerRev = motor.getMotorType().getTicksPerRev();
        if (ticksPerRev <= 0) {
            ticksPerRev = FALLBACK_TICKS_PER_REV;
        }
        double rpm = motor.getVelocity() / ticksPerRev * 60.0;  // getVelocity() = ticks/sec
        telemetry.addData(label, "power %+.2f | %+.0f RPM", motor.getPower(), rpm);
    }
}
