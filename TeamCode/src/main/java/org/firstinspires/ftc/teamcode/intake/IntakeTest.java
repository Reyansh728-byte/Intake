package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Intake Test", group = "Test")
public class IntakeTest extends OpMode {

    private Scoring scoring;
    private Drivetrain drivetrain;

    private boolean prevL1 = false;
    private boolean prevTriangle = false;
    private boolean prevDpadUp = false;
    private boolean prevDpadDown = false;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        scoring = new Scoring(hardwareMap, telemetry);
        drivetrain = new Drivetrain(hardwareMap);

        scoring.init();
    }

    @Override
    public void loop() {
        // Mecanum drivetrain on gamepad1 sticks
        double forward = -gamepad1.left_stick_y;
        double strafe = gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;
        drivetrain.driveMecanum(forward, strafe, turn);

        // L1 (left_bumper): toggle gate UP / DOWN on press
        boolean l1 = gamepad1.left_bumper;
        if (l1 && !prevL1) {
            if (scoring.intake.isGateUp()) {
                scoring.intake.gateDown();
            } else {
                scoring.intake.gateUp();
            }
        }
        prevL1 = l1;

        // Triangle: toggle intake on/off at high INTAKE_RPM
        boolean triangle = gamepad1.triangle;
        if (triangle && !prevTriangle) {
            if (scoring.intake.getTargetRPM() > 0) {
                scoring.intake.stop();
            } else {
                scoring.intake.start();
            }
        }
        prevTriangle = triangle;

        // D-Pad Up / Down: step INTAKE_RPM by +-200 up to MAX_INTAKE_RPM
        boolean dpadUp = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;
        if (dpadUp && !prevDpadUp) {
            IntakeSubsystem.INTAKE_RPM = Range.clip(
                    IntakeSubsystem.INTAKE_RPM + 200, 0, IntakeSubsystem.MAX_INTAKE_RPM);
            if (scoring.intake.getTargetRPM() > 0) {
                scoring.intake.setTargetRPM(IntakeSubsystem.INTAKE_RPM);
            }
        }
        if (dpadDown && !prevDpadDown) {
            IntakeSubsystem.INTAKE_RPM = Range.clip(
                    IntakeSubsystem.INTAKE_RPM - 200, 0, IntakeSubsystem.MAX_INTAKE_RPM);
            if (scoring.intake.getTargetRPM() > 0) {
                scoring.intake.setTargetRPM(IntakeSubsystem.INTAKE_RPM);
            }
        }
        prevDpadUp = dpadUp;
        prevDpadDown = dpadDown;

        scoring.update(gamepad1);
        scoring.telemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        scoring.stop();
        drivetrain.stop();
    }
}