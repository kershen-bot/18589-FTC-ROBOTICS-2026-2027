// KershenIsMadNow - single-file TeleOp. Nothing else needed.
// Upload to OnBot Java (192.168.43.1:8080) into the teamcode folder, build, then pick
// "KershenIsMadNow" in the TeleOp list on the Driver Hub.
//
// Robot configuration names (exact, case-sensitive):
//   Motors:  Fl, Fr, Launcher      Servos (continuous rotation):  Sl, Sr
package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@TeleOp(name = "KershenIsMadNow", group = "StarterBot")
public class KershenIsMadNow extends OpMode {

    // Encoder ticks per revolution of the launcher wheel. 28 = bare motor. With a gearbox,
    // use 28 * gear ratio, otherwise the RPM shown in telemetry is wrong.
    public static final double LAUNCHER_TICKS_PER_REV = 28.0;

    // The launcher runs at full power (1.0) when on. It counts as ready once its speed
    // reaches LAUNCHER_MIN_VELOCITY ticks/s (2571 is about 5500 RPM at 28 ticks/rev).
    public static final double LAUNCHER_MIN_VELOCITY = 2571;
    private static final double LAUNCHER_CURRENT_ALERT_AMPS = 10.0;

    private static final double STICK_DEADZONE = 0.05;
    private static final double TRIGGER_THRESHOLD = 0.1;

    private DcMotor Fl;
    private DcMotor Fr;
    private DcMotorEx Launcher;
    private CRServo Sl;
    private CRServo Sr;

    // Y toggles the launcher on/off. yWasPressed catches only the moment the button goes down.
    private boolean launcherToggledOn = false;
    private boolean yWasPressed = false;

    // X toggles the servos on/off the same way.
    private boolean servosToggledOn = false;
    private boolean xWasPressed = false;

    private double flPower;
    private double frPower;
    private double servoPower;

    @Override
    public void init() {
        // Names must match the robot configuration on the Driver Hub exactly.
        Fl = hardwareMap.get(DcMotor.class, "Fl");
        Fr = hardwareMap.get(DcMotor.class, "Fr");
        Launcher = hardwareMap.get(DcMotorEx.class, "Launcher");
        Sl = hardwareMap.get(CRServo.class, "Sl");
        Sr = hardwareMap.get(CRServo.class, "Sr");

        // Left side reversed so pushing the stick forward drives forward.
        // Swap these two if the robot drives backwards on the first test.
        Fl.setDirection(DcMotor.Direction.REVERSE);
        Fr.setDirection(DcMotor.Direction.FORWARD);
        Fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        Fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Raw full power, no speed limit from the controller. Encoder reads (velocity, RPM)
        // still work. FLOAT lets the flywheel coast down instead of braking.
        Launcher.setDirection(DcMotorSimple.Direction.REVERSE);
        Launcher.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        Launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        Launcher.setCurrentAlert(LAUNCHER_CURRENT_ALERT_AMPS, CurrentUnit.AMPS);

        // Both servos pull game elements in, so one runs reversed.
        Sr.setDirection(DcMotorSimple.Direction.REVERSE);

        stopMechanisms();
        launcherToggledOn = false;
        servosToggledOn = false;
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        // Drive: left stick forward/back, right stick turn (Fl and Fr move together).
        double forward = -deadzone(gamepad1.left_stick_y);
        double turn = deadzone(gamepad1.right_stick_x);
        drive(forward, turn);

        // Both controllers share the mechanism controls.
        // Left trigger = servos in (hold), X = servos on/off (toggle), right trigger = launcher (hold), Y = launcher on/off (toggle),
        // left bumper = servos and launcher at once.
        boolean both = gamepad1.left_bumper || gamepad2.left_bumper;
        boolean xPressed = gamepad1.x || gamepad2.x;
        if (xPressed && !xWasPressed) {
            servosToggledOn = !servosToggledOn;
        }
        xWasPressed = xPressed;

        boolean servosOn = both
                || servosToggledOn
                || gamepad1.left_trigger > TRIGGER_THRESHOLD
                || gamepad2.left_trigger > TRIGGER_THRESHOLD;
        boolean yPressed = gamepad1.y || gamepad2.y;
        if (yPressed && !yWasPressed) {
            launcherToggledOn = !launcherToggledOn;
        }
        yWasPressed = yPressed;

        boolean launcherOn = both
                || launcherToggledOn
                || gamepad1.right_trigger > TRIGGER_THRESHOLD
                || gamepad2.right_trigger > TRIGGER_THRESHOLD;

        setServos(servosOn ? -1.0 : 0.0);

        if (launcherOn) {
            // Full power = the fastest the motor can spin (no velocity cap).
            Launcher.setPower(1);
        } else {
            Launcher.setPower(0);
        }
        boolean ready = launcherOn && Launcher.getVelocity() >= LAUNCHER_MIN_VELOCITY;

        addTelemetry(ready);
    }

    @Override
    public void stop() {
        drive(0, 0);
        stopMechanisms();
    }

    private static double deadzone(double value) {
        return Math.abs(value) < STICK_DEADZONE ? 0 : value;
    }

    /** Fl and Fr always get their power together, scaled so neither goes past 1.0. */
    private void drive(double forward, double turn) {
        flPower = forward + turn;
        frPower = forward - turn;
        double max = Math.max(Math.abs(flPower), Math.abs(frPower));
        if (max > 1.0) {
            flPower /= max;
            frPower /= max;
        }
        Fl.setPower(flPower);
        Fr.setPower(frPower);
    }

    /** Sl and Sr always get their power together. */
    private void setServos(double power) {
        servoPower = Range.clip(power, -1.0, 1.0);
        Sl.setPower(servoPower);
        Sr.setPower(servoPower);
    }

    private void stopMechanisms() {
        Launcher.setPower(0);
        setServos(0);
    }

    private void addTelemetry(boolean launcherReady) {
        double rpm = Launcher.getVelocity() * 60.0 / LAUNCHER_TICKS_PER_REV;
        telemetry.addData("Drive (Fl/Fr)", "%.2f / %.2f", flPower, frPower);
        telemetry.addData("Servos (Sl/Sr)", "%.2f", servoPower);
        telemetry.addData("Launcher power", "%.2f", Launcher.getPower());
        telemetry.addData("Launcher velocity (ticks/s)", "%.0f", Launcher.getVelocity());
        telemetry.addData("Launcher RPM", "%.0f", rpm);
        telemetry.addData("Launcher current (A)", "%.2f", Launcher.getCurrent(CurrentUnit.AMPS));
        telemetry.addData("Launcher over current", Launcher.isOverCurrent());
        telemetry.addData("Launcher ready", launcherReady);
    }
}
