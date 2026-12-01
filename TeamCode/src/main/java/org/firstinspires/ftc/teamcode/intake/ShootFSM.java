package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class ShootFSM {

    public enum State { IDLE, SPINUP, FEED }

    public static double FEED_PULSE_SEC = 0.22;
    public static double MAX_TOTAL_FEED_SEC = 3.0;
    public static double SPINUP_TIMEOUT = 2.0;
    public static boolean FEED_ON_TIMEOUT = false;
    public static double FEED_START_TIMEOUT = 1.5;

    private final ShooterSubsystem shooter;
    private final IntakeFSM intakeFSM;

    private State state = State.IDLE;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime totalFeedTimer = new ElapsedTime();
    private final ElapsedTime pulseTimer = new ElapsedTime();
    private boolean feedStarted = false;
    private boolean pulsing = false;

    public ShootFSM(ShooterSubsystem shooter, IntakeFSM intakeFSM) {
        this.shooter = shooter;
        this.intakeFSM = intakeFSM;
    }

    public void start() {
        if (state == State.IDLE) setState(State.SPINUP);
    }

    public void cancel() {
        if (state != State.IDLE) {
            setState(State.IDLE);
            shooter.stopPrefire();
            intakeFSM.stop();
        }
    }

    public boolean isBusy() { return state != State.IDLE; }
    public State getState() { return state; }

    public void update() {
        switch (state) {
            case IDLE:
                break;

            case SPINUP:
                intakeFSM.startIntake();
                boolean timedOut = FEED_ON_TIMEOUT
                        && shooter.getTargetRPM() > 0
                        && timer.seconds() >= SPINUP_TIMEOUT;
                if (shooter.isReady() || timedOut) {
                    setState(State.FEED);
                    totalFeedTimer.reset();
                    pulseTimer.reset();
                    pulsing = true;
                    shooter.startPrefire();
                    intakeFSM.startTransfer();
                }
                break;

            case FEED:
                if (totalFeedTimer.seconds() >= MAX_TOTAL_FEED_SEC) {
                    cancel();
                    break;
                }

                if (!feedStarted) {
                    intakeFSM.startTransfer();
                    if (intakeFSM.isFeeding()) {
                        feedStarted = true;
                        pulseTimer.reset();
                        pulsing = true;
                    } else if (timer.seconds() >= FEED_START_TIMEOUT) {
                        cancel();
                    }
                    break;
                }

                if (pulsing) {
                    intakeFSM.startTransfer();
                    if (pulseTimer.seconds() >= FEED_PULSE_SEC) {
                        pulsing = false;
                        intakeFSM.startIntake();
                    }
                } else {
                    intakeFSM.startIntake();
                    if (shooter.isReady()) {
                        pulsing = true;
                        pulseTimer.reset();
                        intakeFSM.startTransfer();
                    }
                }
                break;
        }
    }

    private void setState(State s) {
        state = s;
        timer.reset();
        feedStarted = false;
        pulsing = false;
    }

    public void telemetry(Telemetry t) {
        t.addData("Shoot State", state);
    }
}