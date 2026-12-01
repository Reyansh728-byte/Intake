package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeFSM {

    public enum State { IDLE, INTAKE, GATE_OPENING, TRANSFER, REVERSE, UNJAM }

    // 6000 rpm motor geared 20:61 -> roller RPM at 100% power
    public static double MAX_ROLLER_RPM = 6000.0 * 20.0 / 61.0; // ≈ 1967

    public static double REVERSE_POWER = -0.50;
    public static double GATE_OPEN_TIME = 0.20;

    // Disabled by default so a full 4-ball load does not trigger false reverse unjams
    public static boolean STALL_PROTECTION = false;
    public static double STALL_AMPS = 11.0;
    public static double STALL_TIME = 0.35;
    public static double UNJAM_TIME = 0.25;

    private final IntakeSubsystem intake;

    private State state = State.IDLE;
    private State resumeState = State.IDLE;
    private double intakeRPM = 697;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime stallTimer = new ElapsedTime();
    private boolean overCurrent = false;

    public IntakeFSM(IntakeSubsystem intake) {
        this.intake = intake;
    }

    public void startIntake() {
        request(State.INTAKE);
    }

    public void startTransfer() {
        if (state == State.TRANSFER) return;
        request(IntakeSubsystem.USE_GATE ? State.GATE_OPENING : State.TRANSFER);
    }

    public void startReverse() {
        if (state != State.REVERSE) setState(State.REVERSE);
    }

    public void stop() {
        if (state != State.IDLE) setState(State.IDLE);
    }

    public void setIntakeRPM(double rpm) { intakeRPM = rpm; }
    public double getIntakeRPM()         { return intakeRPM; }
    public State getState()              { return state; }

    public boolean isGateOpen() {
        return state == State.GATE_OPENING || state == State.TRANSFER
                || (state == State.UNJAM && intake.isGateUp());
    }

    public boolean isFeeding() { return state == State.TRANSFER; }

    public void update() {
        double forwardPower = Math.min(1.0, Math.max(0.0, intakeRPM / MAX_ROLLER_RPM));

        switch (state) {
            case IDLE:
                intake.gateDown();
                intake.setPower(0);
                break;

            case INTAKE:
                intake.gateDown();
                intake.setPower(forwardPower);
                checkStall();
                break;

            case GATE_OPENING:
                intake.gateUp();
                intake.setPower(0);
                if (stateTimer.seconds() >= GATE_OPEN_TIME) setState(State.TRANSFER);
                break;

            case TRANSFER:
                intake.gateUp();
                intake.setPower(forwardPower);
                checkStall();
                break;

            case REVERSE:
                intake.gateDown();
                intake.setPower(REVERSE_POWER);
                break;

            case UNJAM:
                intake.setPower(REVERSE_POWER);
                if (stateTimer.seconds() >= UNJAM_TIME) setState(resumeState);
                break;
        }
    }

    public void telemetry(Telemetry t) {
        t.addData("Intake State", state);
    }

    private void request(State target) {
        if (state == State.UNJAM) {
            resumeState = target;
            return;
        }
        if (state != target) setState(target);
    }

    private void setState(State s) {
        state = s;
        stateTimer.reset();
        overCurrent = false;
    }

    private void checkStall() {
        if (!STALL_PROTECTION) return;

        if (intake.readCurrentAmps() > STALL_AMPS) {
            if (!overCurrent) {
                overCurrent = true;
                stallTimer.reset();
            } else if (stallTimer.seconds() >= STALL_TIME) {
                resumeState = state;
                setState(State.UNJAM);
            }
        } else {
            overCurrent = false;
        }
    }
}