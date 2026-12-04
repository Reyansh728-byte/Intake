package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeFSM {

    public enum State { IDLE, INTAKING, TRANSFERRING }

    private final IntakeSubsystem intake;
    private State state = State.IDLE;
    private final ElapsedTime stateTimer = new ElapsedTime();
    private double desiredIntakeRPM = IntakeSubsystem.INTAKE_RPM;

    public IntakeFSM(IntakeSubsystem intake) {
        this.intake = intake;
    }

    public void setIntakeRPM(double rpm) {
        this.desiredIntakeRPM = rpm;
        if (state == State.INTAKING) {
            intake.setTargetRPM(desiredIntakeRPM);
        }
    }

    public void startIntake() {
        intake.setTargetRPM(desiredIntakeRPM);
        if (state != State.INTAKING) {
            state = State.INTAKING;
            stateTimer.reset();
        }
    }

    public void startTransfer() {
        intake.gateUp();
        intake.setTargetRPM(IntakeSubsystem.TRANSFER_INTAKE_RPM);
        if (state != State.TRANSFERRING) {
            state = State.TRANSFERRING;
            stateTimer.reset();
        }
    }

    public void stop() {
        intake.setTargetRPM(0);
        intake.gateDown();
        state = State.IDLE;
        stateTimer.reset();
    }

    public boolean isFeeding() {
        return state == State.TRANSFERRING;
    }

    public State getState() {
        return state;
    }

    public void update() {
        intake.update();
    }

    public void telemetry(Telemetry t) {
        t.addData("Intake State", state);
        t.addData("Intake Target RPM", "%.0f", intake.getTargetRPM());
        t.addData("Intake Actual RPM", "%.0f", intake.getRPM());
        t.addData("Gate Up", intake.isGateUp() ? "YES" : "NO");
    }
}