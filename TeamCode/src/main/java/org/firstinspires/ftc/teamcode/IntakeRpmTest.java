package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@TeleOp(name = "Final: Manual Gate, Intake & Backspin TeleOp (PS)", group = "Test")
public class IntakeRpmTest extends LinearOpMode {

    // === DRIVER HUB HARDWARE NAMES (Configuration: "intake") ===
    private static final String INTAKE_NAME = "intake";
    private static final String LEFT_OUTTAKE_NAME = "leftOuttake";
    private static final String RIGHT_OUTTAKE_NAME = "rightOuttake";

    // === MOTOR & GEARING CONSTANTS ===
    private static final double MOTOR_MAX_RPM = 6000.0;
    private static final double TICKS_PER_REV = 28.0;
    private static final double INTAKE_GEAR_RATIO = 20.0 / 61.0;
    private static final double INTAKE_MAX_OUTPUT_RPM = MOTOR_MAX_RPM * INTAKE_GEAR_RATIO; // ~1967 RPM

    // === RPM STEP, RECOVERY GATING & BACKSPIN CONSTANTS ===
    private static final double OUTTAKE_FINE_STEP = 100.0;
    private static final double OUTTAKE_COARSE_STEP = 500.0;
    private static final double SCORE_BOOST_RPM = 250.0;
    private static final double INTAKE_RPM_STEP = 100.0;

    private static final double RPM_READY_TOLERANCE = 140.0;
    private static final double RECOVERY_KP = 0.00018;
    private static final double SHOT_RECOVERY_SEC = 0.22;
    private static final double BACKSPIN_STEP = 0.02;
    private static final double DEFAULT_BACKSPIN_DIFF = 0.06;

    @Override
    public void runOpMode() {
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, INTAKE_NAME);
        DcMotorEx leftOuttake = hardwareMap.get(DcMotorEx.class, LEFT_OUTTAKE_NAME);
        DcMotorEx rightOuttake = hardwareMap.get(DcMotorEx.class, RIGHT_OUTTAKE_NAME);

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        leftOuttake.setDirection(DcMotorSimple.Direction.FORWARD);
        rightOuttake.setDirection(DcMotorSimple.Direction.REVERSE);

        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftOuttake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightOuttake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftOuttake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        rightOuttake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        double targetOuttakeRpm = 4800.0;
        double targetIntakeRpm = INTAKE_MAX_OUTPUT_RPM;
        double backspinDiff = DEFAULT_BACKSPIN_DIFF;

        boolean outtakeOn = false;
        boolean intakeOn = false;
        boolean reverseIntake = false;
        boolean wasReadyToFeed = false;

        boolean prevUp = false, prevDown = false, prevRight = false, prevLeft = false;
        boolean prevRb = false, prevLb = false;
        boolean prevCross = false, prevCircle = false, prevSquare = false, prevTriangle = false;

        ElapsedTime shotRecoveryTimer = new ElapsedTime();
        shotRecoveryTimer.reset();

        waitForStart();

        while (opModeIsActive()) {
            boolean up = gamepad1.dpad_up;
            boolean down = gamepad1.dpad_down;
            boolean right = gamepad1.dpad_right;
            boolean left = gamepad1.dpad_left;
            boolean rb = gamepad1.right_bumper;
            boolean lb = gamepad1.left_bumper;
            boolean cross = gamepad1.a;
            boolean circle = gamepad1.b;
            boolean square = gamepad1.x;
            boolean triangle = gamepad1.y;
            boolean holdIntakeMax = gamepad1.left_trigger > 0.25;

            if (up && !prevUp) {
                targetOuttakeRpm = Math.min(MOTOR_MAX_RPM, targetOuttakeRpm + OUTTAKE_FINE_STEP);
            }
            if (down && !prevDown) {
                targetOuttakeRpm = Math.max(0.0, targetOuttakeRpm - OUTTAKE_FINE_STEP);
            }
            if (rb && !prevRb) {
                targetOuttakeRpm = Math.min(MOTOR_MAX_RPM, targetOuttakeRpm + OUTTAKE_COARSE_STEP);
            }
            if (lb && !prevLb) {
                targetOuttakeRpm = Math.max(0.0, targetOuttakeRpm - OUTTAKE_COARSE_STEP);
            }
            if (triangle && !prevTriangle) {
                targetOuttakeRpm = Math.min(MOTOR_MAX_RPM, targetOuttakeRpm + SCORE_BOOST_RPM);
                outtakeOn = true;
            }

            if (right && !prevRight) {
                if (outtakeOn) {
                    backspinDiff = Math.min(0.25, backspinDiff + BACKSPIN_STEP);
                } else {
                    targetIntakeRpm = Math.min(INTAKE_MAX_OUTPUT_RPM, targetIntakeRpm + INTAKE_RPM_STEP);
                }
            }
            if (left && !prevLeft) {
                if (outtakeOn) {
                    backspinDiff = Math.max(-0.25, backspinDiff - BACKSPIN_STEP);
                } else {
                    targetIntakeRpm = Math.max(0.0, targetIntakeRpm - INTAKE_RPM_STEP);
                }
            }

            if (cross && !prevCross) {
                outtakeOn = !outtakeOn;
            }
            if (circle && !prevCircle) {
                intakeOn = !intakeOn;
                reverseIntake = false;
            }
            if (square && !prevSquare) {
                reverseIntake = !reverseIntake;
                intakeOn = reverseIntake;
            }

            prevUp = up;
            prevDown = down;
            prevRight = right;
            prevLeft = left;
            prevRb = rb;
            prevLb = lb;
            prevCross = cross;
            prevCircle = circle;
            prevSquare = square;
            prevTriangle = triangle;

            double leftEncRpm = (leftOuttake.getVelocity() / TICKS_PER_REV) * 60.0;
            double rightEncRpm = (rightOuttake.getVelocity() / TICKS_PER_REV) * 60.0;
            double avgOuttakeRpm = 0.5 * (Math.abs(leftEncRpm) + Math.abs(rightEncRpm));

            double basePower = outtakeOn ? Math.max(0.0, Math.min(1.0, targetOuttakeRpm / MOTOR_MAX_RPM)) : 0.0;
            double rpmError = outtakeOn ? (targetOuttakeRpm - avgOuttakeRpm) : 0.0;
            double recoveryBoost = outtakeOn ? Math.max(0.0, rpmError * RECOVERY_KP) : 0.0;
            double effectiveBasePower = outtakeOn ? Math.max(0.0, Math.min(1.0, basePower + recoveryBoost)) : 0.0;

            double leftPower = outtakeOn
                    ? Math.max(0.0, Math.min(1.0, effectiveBasePower * (1.0 - backspinDiff)))
                    : 0.0;
            double rightPower = outtakeOn
                    ? Math.max(0.0, Math.min(1.0, effectiveBasePower * (1.0 + backspinDiff)))
                    : 0.0;

            leftOuttake.setPower(leftPower);
            rightOuttake.setPower(rightPower);

            boolean flywheelAtSpeed = outtakeOn
                    && (Math.abs(targetOuttakeRpm - avgOuttakeRpm) <= RPM_READY_TOLERANCE);
            boolean recoveryComplete = shotRecoveryTimer.seconds() >= SHOT_RECOVERY_SEC;
            boolean readyToFeed = flywheelAtSpeed && recoveryComplete;

            if (wasReadyToFeed && !readyToFeed) {
                shotRecoveryTimer.reset();
            }
            wasReadyToFeed = readyToFeed;

            double intakeMag = holdIntakeMax
                    ? 1.0
                    : Math.max(0.0, Math.min(1.0, targetIntakeRpm / INTAKE_MAX_OUTPUT_RPM));
            double appliedIntakePower = 0.0;
            if (holdIntakeMax) {
                appliedIntakePower = 1.0;
            } else if (reverseIntake) {
                appliedIntakePower = -intakeMag;
            } else if (intakeOn) {
                appliedIntakePower = intakeMag;
            }
            intake.setPower(appliedIntakePower);

            double intakeEncoderRpm = (intake.getVelocity() / TICKS_PER_REV) * 60.0 * INTAKE_GEAR_RATIO;

            telemetry.addData("Manual Gate Cue", readyToFeed ? "OPEN GATE (READY)" : "HOLD / RECOVERING");
            telemetry.addData("Outtake Target / Avg RPM", "%.0f / %.0f (L:%.0f R:%.0f)",
                    targetOuttakeRpm, avgOuttakeRpm, leftEncRpm, rightEncRpm);
            telemetry.addData("Backspin Diff (L/R)", "%+.0f%% (L:%.2f R:%.2f)",
                    backspinDiff * 100.0, leftPower, rightPower);
            telemetry.addData("Intake Cmd / Enc RPM", "%.0f%% / %.0f (%s)",
                    appliedIntakePower * 100.0, intakeEncoderRpm,
                    holdIntakeMax ? "MAX L2" : (reverseIntake ? "REV" : (intakeOn ? "FWD" : "OFF")));
            telemetry.update();
        }
    }
}