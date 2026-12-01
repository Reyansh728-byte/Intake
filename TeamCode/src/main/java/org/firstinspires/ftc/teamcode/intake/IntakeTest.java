package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Intake Test", group = "Test")
public class IntakeTest extends OpMode {

    private Scoring scoring;
    private boolean prevL1 = false;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(100);
        scoring = new Scoring(hardwareMap, telemetry);
        scoring.init();
    }

    @Override
    public void loop() {
        boolean l1 = gamepad1.left_bumper;
        if (l1 && !prevL1) {
            if (scoring.intake.isGateUp()) {
                scoring.intake.gateDown();
            } else {
                scoring.intake.gateUp();
            }
        }
        prevL1 = l1;

        scoring.update(gamepad1);
        scoring.telemetry();
        telemetry.update();
    }

    @Override
    public void stop() {
        scoring.stop();
    }
}