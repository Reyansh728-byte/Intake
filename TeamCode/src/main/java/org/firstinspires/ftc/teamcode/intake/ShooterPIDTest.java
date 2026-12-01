package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Shooter PID Test", group = "Test")
public class ShooterPIDTest extends OpMode {

    // ---------------- hardware ----------------
    public static String LEFT_NAME  = "leftOuttake";
    public static String RIGHT_NAME = "rightOuttake"; // single encoder wire is here

    // Both motors enabled; single encoder on rightOuttake measures the shared axle
    public static boolean USE_LEFT = true;
    public static DcMotorSimple.Direction LEFT_DIR  = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction RIGHT_DIR = DcMotorSimple.Direction.REVERSE;

    public static boolean INVERT_ENCODER = true; // flips negative encoder velocity to positive
    public static double TICKS_PER_REV = 28.0;

    // ---------------- target RPM ----------------
    public static double START_RPM = 3000;
    public static double RPM_STEP  = 50;
    public static double MIN_RPM   = 500;
    public static double MAX_RPM   = 5400;

    // ---------------- gains ----------------
    public static double kS = 0.066;
    public static double kF = 0.000189;
    public static double kP = 0.0010;
    public static double kF_STEP = 0.000005;
    public static double kP_STEP = 0.0001;

    // ---------------- intake ----------------
    public static double COLLECT_POWER = 1600.0 / 1967.0;
    public static double FEED_POWER    = 1750.0 / 1967.0;

    // ---------------- power mode ----------------
    public static double FIXED_POWER_START = 0.539;
    public static double POWER_STEP = 0.01;

    // ---------------- safety ----------------
    public static double NO_ENCODER_TIMEOUT = 1.0;

    private DcMotorEx left, right;
    private IntakeSubsystem intake;
    private boolean collecting = false;
    private boolean feeding = false;
    private double rpmBeforeFeed = 0, lowestRpmInFeed = 0;
    private String lastFeed = "none yet";
    private boolean powerMode = false;
    private enum MotorMode { BOTH, RIGHT_ONLY, LEFT_ONLY }
    private MotorMode motorMode = MotorMode.BOTH;
    private DcMotorSimple.Direction leftDir = LEFT_DIR;
    private double fixedPower = FIXED_POWER_START;

    private boolean shooterOn = false;
    private double targetRPM = START_RPM;
    private double measuredRPM = 0, error = 0, power = 0;
    private String warning = "";

    private final ElapsedTime noEncoderTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private boolean pCross, pCircle, pUp, pDown, pRight, pLeft, pR1, pL1, pTriangle, pSquare, pShare;
    private boolean pOptions, pL3;

    @Override
    public void init() {
        left  = USE_LEFT ? hardwareMap.get(DcMotorEx.class, LEFT_NAME) : null;
        right = hardwareMap.get(DcMotorEx.class, RIGHT_NAME);

        if (left != null) left.setDirection(leftDir);
        if (left == null) motorMode = MotorMode.RIGHT_ONLY;
        right.setDirection(RIGHT_DIR);

        DcMotorEx[] motors = (left != null) ? new DcMotorEx[]{left, right} : new DcMotorEx[]{right};
        for (DcMotorEx m : motors) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setPower(0);
        }

        intake = new IntakeSubsystem(hardwareMap, telemetry);
        intake.init();

        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Shooter PID Test ready (BOTH motors, encoder on rightOuttake).");
        telemetry.addLine("Cross = start, Circle = stop, D-pad up/down = RPM");
        telemetry.addLine("D-pad right/left = kF, R1/L1 = kP, Triangle = kP to 0");
        telemetry.addLine("Square = intake on/off, hold R2 = feed balls, Share = power mode");
        telemetry.update();
    }

    @Override
    public void loop() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        if (pressed(gamepad1.cross, pCross))      { shooterOn = true; warning = ""; noEncoderTimer.reset(); }
        if (pressed(gamepad1.circle, pCircle))    shooterOn = false;
        if (pressed(gamepad1.share, pShare))      powerMode = !powerMode;

        boolean optionsPressed = pressed(gamepad1.options, pOptions);
        boolean l3Pressed = pressed(gamepad1.left_stick_button, pL3);
        if (!shooterOn && left != null) {
            if (optionsPressed) {
                leftDir = (leftDir == DcMotorSimple.Direction.FORWARD)
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
                left.setDirection(leftDir);
            }
            if (l3Pressed) {
                motorMode = motorMode == MotorMode.BOTH ? MotorMode.RIGHT_ONLY
                        : motorMode == MotorMode.RIGHT_ONLY ? MotorMode.LEFT_ONLY
                          : MotorMode.BOTH;
            }
        }
        if (pressed(gamepad1.dpad_up, pUp)) {
            if (powerMode) fixedPower += POWER_STEP; else targetRPM += RPM_STEP;
        }
        if (pressed(gamepad1.dpad_down, pDown)) {
            if (powerMode) fixedPower -= POWER_STEP; else targetRPM -= RPM_STEP;
        }
        if (pressed(gamepad1.dpad_right, pRight)) kF += kF_STEP;
        if (pressed(gamepad1.dpad_left, pLeft))   kF -= kF_STEP;
        if (pressed(gamepad1.right_bumper, pR1))  kP += kP_STEP;
        if (pressed(gamepad1.left_bumper, pL1))   kP -= kP_STEP;
        if (pressed(gamepad1.triangle, pTriangle)) kP = 0;
        if (pressed(gamepad1.square, pSquare))    collecting = !collecting;

        pCross = gamepad1.cross; pCircle = gamepad1.circle;
        pUp = gamepad1.dpad_up; pDown = gamepad1.dpad_down;
        pRight = gamepad1.dpad_right; pLeft = gamepad1.dpad_left;
        pR1 = gamepad1.right_bumper; pL1 = gamepad1.left_bumper; pTriangle = gamepad1.triangle;
        pSquare = gamepad1.square; pShare = gamepad1.share;
        pOptions = gamepad1.options; pL3 = gamepad1.left_stick_button;

        targetRPM = Range.clip(targetRPM, MIN_RPM, MAX_RPM);
        fixedPower = Range.clip(fixedPower, 0.0, 1.0);
        kF = Math.max(0, kF);
        kP = Math.max(0, kP);

        double rawTicksPerSec = right.getVelocity();
        double ticksPerSec = INVERT_ENCODER ? -rawTicksPerSec : rawTicksPerSec;
        measuredRPM = ticksPerSec * 60.0 / TICKS_PER_REV;

        if (shooterOn && powerMode) {
            power = fixedPower;
            error = 0;
        } else if (shooterOn) {
            error = targetRPM - measuredRPM;
            double feedforward = kS + kF * targetRPM;
            double feedback    = kP * error;
            power = Range.clip(feedforward + feedback, 0.0, 1.0);

            if (Math.abs(ticksPerSec) > 1) noEncoderTimer.reset();
            if (noEncoderTimer.seconds() > NO_ENCODER_TIMEOUT) {
                shooterOn = false;
                warning = "STOPPED: " + RIGHT_NAME + " encoder reads 0. Check encoder cable/port.";
            }
        }
        if (!shooterOn) {
            error = 0;
            power = 0;
        }

        if (left != null) left.setPower(motorMode == MotorMode.RIGHT_ONLY ? 0 : power);
        right.setPower(motorMode == MotorMode.LEFT_ONLY ? 0 : power);

        boolean feedHeld = gamepad1.right_trigger > 0.5;
        if (feedHeld && !feeding) {
            rpmBeforeFeed = measuredRPM;
            lowestRpmInFeed = measuredRPM;
        }
        if (feedHeld) lowestRpmInFeed = Math.min(lowestRpmInFeed, measuredRPM);
        if (!feedHeld && feeding) {
            lastFeed = String.format("before %.0f, lowest %.0f, drop %.0f RPM",
                    rpmBeforeFeed, lowestRpmInFeed, rpmBeforeFeed - lowestRpmInFeed);
        }
        feeding = feedHeld;

        if (feeding)         intake.setPower(FEED_POWER);
        else if (collecting) intake.setPower(COLLECT_POWER);
        else                 intake.setPower(0);

        telemetry.addData("Shooter", shooterOn ? "ON" : "OFF");
        telemetry.addData("Motors", motorMode + (left != null ? "  (L3 to change, shooter off)" : "  (USE_LEFT = false)"));
        if (left != null)
            telemetry.addData("Left direction", leftDir + "  (Options to flip, shooter off)");
        telemetry.addData("Mode", powerMode
                ? String.format("POWER (fixed %.3f) - Share to switch", fixedPower)
                : "PID (holds target RPM) - Share to switch");
        telemetry.addData("Target RPM", "%.0f", targetRPM);
        telemetry.addData("Actual RPM", "%.0f", measuredRPM);
        telemetry.addData("Error RPM", "%.0f", error);
        telemetry.addData("Motor power", "%.3f", power);
        telemetry.addData("kS", "%.3f", kS);
        telemetry.addData("kF", "%.6f", kF);
        telemetry.addData("kP", "%.6f", kP);
        telemetry.addData("Encoder ticks/s (raw)", "%.0f", ticksPerSec);
        telemetry.addData("Intake", feeding ? "FEEDING" : collecting ? "COLLECTING" : "OFF");
        telemetry.addData("Last feed (RPM)", lastFeed);
        telemetry.addData("Loop time (ms)", "%.1f", loopMs);
        if (!warning.isEmpty()) telemetry.addLine("!! " + warning);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (left != null) left.setPower(0);
        right.setPower(0);
        intake.setPower(0);
    }

    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }
}