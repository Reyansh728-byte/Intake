package org.firstinspires.ftc.teamcode.intake;

import android.util.Log;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Locale;

public class ShooterSubsystem {

    // ---------------- hardware ----------------
    public static String LEFT_NAME  = "leftOuttake";
    public static String RIGHT_NAME = "rightOuttake";

    public enum OuttakeMotors { LEFT_ONLY, RIGHT_ONLY, BOTH }

    // Both outtake motors run together; single encoder wire is on rightOuttake
    public static OuttakeMotors OUTTAKE_MOTORS = OuttakeMotors.BOTH;
    public static DcMotorSimple.Direction LEFT_DIR  = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction RIGHT_DIR = DcMotorSimple.Direction.REVERSE;

    public static String ENCODER_NAME = "rightOuttake";
    public static boolean USE_ENCODER = true;
    public static boolean INVERT_ENCODER = true; // flips negative encoder velocity to positive RPM
    public static double TICKS_PER_REV = 28.0;
    public static double GEAR_RATIO = 1.0;

    // ---------------- speed control ----------------
    public static double kS = 0.066;
    public static double kF = 0.000189;
    public static double kP = 0.0010;
    public static double kI = 0.00025;
    public static double I_MAX_POWER = 0.15;
    public static double MAX_POWER = 1.0;

    public static double READY_TOL_RPM = 75;
    public static double SPINUP_TIME = 1.0;

    // ---------------- per-ball offsets ----------------
    // Kept at 0 so targets stay consistent across all 4 balls
    public static boolean RAMP_ENABLED = true;
    public static double[] BALL_OFFSETS = {0, 0, 0, 0};

    // ---------------- predictive prefire boost ----------------
    // Smoothly adds +0.10 power over 0.25s during a burst to counter multi-ball RPM sag
    public static boolean PREFIRE_ENABLED = true;
    public static double PREFIRE_POWER_BOOST = 0.10;
    public static double PREFIRE_RAMP_SEC = 0.25;
    public static double PREFIRE_HOLD_SEC = 0.15;
    public static double PREFIRE_DECAY_SEC = 0.15;

    // ---------------- ball detection ----------------
    public static boolean COUNT_BY_RPM = true;
    public static double DIP_FRACTION = 0.05;
    public static double DIP_MIN_RPM  = 75;
    public static double REARM_RPM = 30;

    public static double SPIKE_AMPS = 0.8;
    public static double REARM_FRACTION = 0.5;
    public static double BASELINE_SMOOTHING = 0.05;
    public static double SETTLE_TIME = 1.0;
    public static double SETTLE_AFTER_CHANGE = 0.3;
    public static double BURST_TIMEOUT = 0.5;

    // ---------------- logcat ----------------
    public static boolean LOGCAT = true;
    public static boolean LOG_EVERY_LOOP = false;
    public static final String LOG_TAG = "ShotLog";

    private final DcMotorEx left;
    private final DcMotorEx right;
    private final DcMotorEx encoderMotor;
    private final Telemetry telemetry;

    private double baseSetting = 0;
    private double setting = 0;
    private double power = 0;
    private boolean ready = false;

    private double rpm = 0, prevRpm1 = 0, prevRpm2 = 0;
    private double minRpmInSpike = 0;
    private boolean encoderWasOk = true;
    private boolean encoderOk = false;
    private double peakRpm = 0, valleyRpm = 0, biggestDip = 0;
    private final ElapsedTime noEncoderTimer = new ElapsedTime();

    private double integralError = 0;
    private long lastPidNanos = 0;

    private boolean prefireActive = false;
    private final ElapsedTime prefireTimer = new ElapsedTime();

    private double amps = 0;
    private double baselineAmps = 0;
    private double peakAmps = 0;
    private double biggestSpike = 0;
    private boolean settled = false;
    private boolean armed = true;
    private int ballIndex = 0;
    private int totalBalls = 0;
    private final ElapsedTime onTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime sinceBall = new ElapsedTime();
    private double settleNeeded = 0;
    private double lastBaseSetting = 0;

    private long nowNanos = 0, lastLoopNanos = 0;
    private long onNanos = -1;
    private long firstBallNanos = 0, lastBallNanos = -1, spikeStartNanos = 0;
    private final ArrayList<Double> intervalsMs = new ArrayList<>();
    private double lastLoggedSetting = 0;
    private String settingReason = "set";

    private String lastShotSummary = "no shot yet";
    private String lastShotIntervals = "";
    private String lastShotSettings = "";
    private final StringBuilder settingsUsed = new StringBuilder();

    public ShooterSubsystem(HardwareMap hw, Telemetry telemetry) {
        this.telemetry = telemetry;

        boolean useLeft  = OUTTAKE_MOTORS != OuttakeMotors.RIGHT_ONLY;
        boolean useRight = OUTTAKE_MOTORS != OuttakeMotors.LEFT_ONLY;

        left  = useLeft  ? hw.get(DcMotorEx.class, LEFT_NAME)  : null;
        right = useRight ? hw.get(DcMotorEx.class, RIGHT_NAME) : null;

        if (left != null) {
            left.setDirection(LEFT_DIR);
            setup(left);
        }
        if (right != null) {
            right.setDirection(RIGHT_DIR);
            setup(right);
        }

        if (!USE_ENCODER) encoderMotor = null;
        else if (right != null && ENCODER_NAME.equals(RIGHT_NAME)) encoderMotor = right;
        else if (left != null && ENCODER_NAME.equals(LEFT_NAME))   encoderMotor = left;
        else encoderMotor = hw.get(DcMotorEx.class, ENCODER_NAME);

        log("INIT,ShotLog v5,motors=%s,encoder=%s,invertEnc=%b,offsets=%s",
                OUTTAKE_MOTORS, ENCODER_NAME, INVERT_ENCODER, Arrays.toString(BALL_OFFSETS));
    }

    private static void setup(DcMotorEx m) {
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    public void init() {
        baseSetting = 0;
        setting = 0;
        integralError = 0;
        lastPidNanos = 0;
        prefireActive = false;
        setPower(0);
        resetDetection();
    }

    public void setTargetRPM(double s) { baseSetting = Math.max(0, s); }
    public double getTargetRPM()       { return baseSetting; }
    public double getRampTargetRPM()   { return setting; }
    public double getPower()           { return power; }
    public double getAmps()            { return amps; }
    public double getRPM()             { return rpm; }
    public boolean isReady()           { return ready; }
    public int getTotalBalls()         { return totalBalls; }

    public void startPrefire() {
        if (!PREFIRE_ENABLED) return;
        prefireActive = true;
        prefireTimer.reset();
    }

    public void stopPrefire() {
        prefireActive = false;
    }

    private double getPrefireBoost() {
        if (!PREFIRE_ENABLED || !prefireActive || setting <= 0) return 0.0;
        double elapsed = prefireTimer.seconds();
        double rampSec = Math.max(0.01, PREFIRE_RAMP_SEC);
        if (elapsed <= rampSec) {
            return PREFIRE_POWER_BOOST * (elapsed / rampSec);
        }
        if (elapsed <= rampSec + PREFIRE_HOLD_SEC) {
            return PREFIRE_POWER_BOOST;
        }
        double decayElapsed = elapsed - (rampSec + PREFIRE_HOLD_SEC);
        double decaySec = Math.max(0.01, PREFIRE_DECAY_SEC);
        if (decayElapsed < decaySec) {
            return PREFIRE_POWER_BOOST * (1.0 - (decayElapsed / decaySec));
        }
        prefireActive = false;
        return 0.0;
    }

    public void stop() {
        baseSetting = 0;
        setting = 0;
        integralError = 0;
        lastPidNanos = 0;
        prefireActive = false;
        setPower(0);
        ready = false;
        resetDetection();
    }

    private void resetDetection() {
        biggestDip = 0;
        ballIndex = 0;
        settled = false;
        armed = true;
        biggestSpike = 0;
    }

    public void update() {
        nowNanos = System.nanoTime();
        double loopDtMs = lastLoopNanos == 0 ? 0 : ms(nowNanos - lastLoopNanos);
        lastLoopNanos = nowNanos;

        prevRpm2 = prevRpm1;
        prevRpm1 = rpm;
        rpm = readRPM();

        if (baseSetting <= 0) {
            if (onNanos >= 0) {
                log("OFF,t_ms=%.1f,balls_total=%d", tOn(), totalBalls);
                onNanos = -1;
            }
            setting = 0;
            integralError = 0;
            lastPidNanos = 0;
            prefireActive = false;
            setPower(0);
            ready = false;
            resetDetection();
            lastBaseSetting = 0;
            return;
        }

        if (onNanos < 0) {
            onNanos = nowNanos;
            onTimer.reset();
            lastBallNanos = -1;
            lastLoggedSetting = 0;
            integralError = 0;
            lastPidNanos = nowNanos;
            startSettling(SETTLE_TIME);
            log("ON,t_ms=0.0,setting=%.0f,offsets=%s", baseSetting, Arrays.toString(BALL_OFFSETS));
        }

        if (baseSetting != lastBaseSetting && lastBaseSetting > 0) {
            startSettling(SETTLE_AFTER_CHANGE);
        }
        lastBaseSetting = baseSetting;

        amps = readAmps();

        if (encoderMotor == null || power <= 0 || Math.abs(rpm) > 5) noEncoderTimer.reset();
        encoderOk = encoderMotor != null && noEncoderTimer.seconds() < 0.5;
        if (!encoderOk && encoderWasOk && encoderMotor != null)
            log("ENCODER_MISSING,t_ms=%.1f", tOn());
        encoderWasOk = encoderOk;

        if (RAMP_ENABLED) detectBalls();

        int i = Math.min(ballIndex, BALL_OFFSETS.length - 1);
        setting = baseSetting + (RAMP_ENABLED ? BALL_OFFSETS[i] : 0);

        if (setting != lastLoggedSetting) {
            log("SETTING,t_ms=%.1f,%.0f->%.0f,power=%.3f->%.3f,reason=%s",
                    tOn(), lastLoggedSetting, setting,
                    powerFor(lastLoggedSetting), powerFor(setting), settingReason);
            lastLoggedSetting = setting;
        }
        settingReason = "set";

        double actual = Math.abs(rpm);
        double ff = setting > 0 ? kS + kF * setting : 0;
        double fb = 0;
        if (encoderOk && setting > 0) {
            double dtSec = (lastPidNanos == 0) ? 0.02 : Math.min(0.05, (nowNanos - lastPidNanos) / 1e9);
            lastPidNanos = nowNanos;
            double err = setting - actual;
            double maxInt = I_MAX_POWER / Math.max(1e-6, kI);
            integralError = Range.clip(integralError + err * dtSec, -maxInt, maxInt);
            fb = kP * err + kI * integralError;
        } else {
            lastPidNanos = nowNanos;
        }
        double prefireBoost = getPrefireBoost();
        setPower(Range.clip(ff + fb + prefireBoost, 0.0, MAX_POWER));

        ready = encoderOk ? Math.abs(setting - actual) <= READY_TOL_RPM
                : onTimer.seconds() >= SPINUP_TIME;

        if (LOG_EVERY_LOOP) {
            log("LOOP,%.1f,%.1f,%.0f,%.2f,%.2f,%.0f,%.3f,%s,%d", tOn(), loopDtMs, rpm, amps, baselineAmps,
                    setting, power, !settled ? "SETTLING" : armed ? "WATCH" : "SPIKE", ballIndex + 1);
        }
    }

    private double powerFor(double s) {
        return s <= 0 ? 0 : Range.clip(kS + kF * s, 0.0, MAX_POWER);
    }

    private double readRPM() {
        if (encoderMotor == null) return 0;
        double rawRpm = encoderMotor.getVelocity() / TICKS_PER_REV * 60.0 * GEAR_RATIO;
        return INVERT_ENCODER ? -rawRpm : rawRpm;
    }

    private double readAmps() {
        double a = 0;
        if (left != null)  a += left.getCurrent(CurrentUnit.AMPS);
        if (right != null) a += right.getCurrent(CurrentUnit.AMPS);
        return a;
    }

    private double dipNeeded() {
        return Math.max(DIP_MIN_RPM, DIP_FRACTION * setting);
    }

    private void startSettling(double seconds) {
        settled = false;
        settleNeeded = seconds;
        settleTimer.reset();
    }

    private boolean countingByRpm() { return COUNT_BY_RPM && encoderOk; }

    private void detectBalls() {
        if (ballIndex > 0 && sinceBall.seconds() > BURST_TIMEOUT) {
            endBurst("no ball for " + Math.round(BURST_TIMEOUT * 1000) + " ms", ballIndex);
            ballIndex = 0;
            settingReason = "burst timeout (back to set)";
        }

        double actual = Math.abs(rpm);

        if (!settled) {
            baselineAmps = amps;
            peakRpm = actual;
            if (settleTimer.seconds() >= settleNeeded) {
                settled = true;
                armed = true;
                log("SETTLED,t_ms=%.1f,counting_by=%s,rpm=%.0f,dip_needed=%.0f,baseline_amps=%.2f",
                        tOn(), countingByRpm() ? "RPM" : "CURRENT", actual, dipNeeded(), baselineAmps);
            }
            return;
        }

        if (countingByRpm()) {
            if (armed) {
                peakRpm = Math.max(peakRpm, actual);
                double ref = Math.min(peakRpm, setting);
                biggestDip = Math.max(biggestDip, ref - actual);
                if (actual < ref - dipNeeded()) {
                    onBall();
                    armed = false;
                    valleyRpm = actual;
                    minRpmInSpike = actual;
                    spikeStartNanos = nowNanos;
                }
            } else {
                if (actual < valleyRpm) valleyRpm = actual;
                minRpmInSpike = Math.min(minRpmInSpike, actual);
                if (actual > valleyRpm + REARM_RPM) {
                    log("CLEARED,t_ms=%.1f,ball=%d,lowest_rpm=%.0f,dip_length_ms=%.1f,rpm_now=%.0f",
                            tOn(), totalBalls, minRpmInSpike, ms(nowNanos - spikeStartNanos), actual);
                    armed = true;
                    peakRpm = actual;
                }
            }
            return;
        }

        if (armed) {
            biggestSpike = Math.max(biggestSpike, amps - baselineAmps);
            if (amps > baselineAmps + SPIKE_AMPS) {
                onBall();
                armed = false;
                peakAmps = amps;
                minRpmInSpike = rpm;
                spikeStartNanos = nowNanos;
            } else {
                baselineAmps += (amps - baselineAmps) * BASELINE_SMOOTHING;
            }
        } else {
            peakAmps = Math.max(peakAmps, amps);
            minRpmInSpike = Math.min(minRpmInSpike, rpm);
            if (amps < baselineAmps + SPIKE_AMPS * REARM_FRACTION) {
                log("CLEARED,t_ms=%.1f,ball=%d,peak_amps=%.2f,spike_length_ms=%.1f,lowest_rpm=%.0f,rpm_now=%.0f",
                        tOn(), totalBalls, peakAmps, ms(nowNanos - spikeStartNanos), minRpmInSpike, rpm);
                armed = true;
            }
        }
    }

    private void onBall() {
        totalBalls++;
        int ballNum = ballIndex + 1;

        if (ballIndex == 0) {
            firstBallNanos = nowNanos;
            intervalsMs.clear();
            settingsUsed.setLength(0);
        }
        double dtPrev = (ballIndex == 0 || lastBallNanos < 0) ? -1 : ms(nowNanos - lastBallNanos);
        if (dtPrev >= 0) intervalsMs.add(round1(dtPrev));
        if (settingsUsed.length() > 0) settingsUsed.append(", ");
        settingsUsed.append(String.format(Locale.US, "%.0f", setting));

        int nextIdx = (ballIndex + 1) % BALL_OFFSETS.length;
        log("BALL,t_ms=%.1f,ball=%d,since_first_ms=%.1f,since_prev_ms=%s,rpm_before=%.0f,rpm_now=%.0f,amps=%.2f,baseline=%.2f,setting=%.0f->%.0f",
                tOn(), ballNum, ms(nowNanos - firstBallNanos),
                dtPrev < 0 ? "first" : String.format(Locale.US, "%.1f", dtPrev),
                Math.max(Math.abs(prevRpm1), Math.abs(prevRpm2)), Math.abs(rpm),
                amps, baselineAmps, setting, baseSetting + BALL_OFFSETS[nextIdx]);

        lastBallNanos = nowNanos;
        sinceBall.reset();

        if (nextIdx == 0) {
            endBurst("all " + BALL_OFFSETS.length + " balls", ballNum);
            settingReason = "after ball " + ballNum + " (back to set)";
        } else {
            settingReason = "after ball " + ballNum;
        }
        ballIndex = nextIdx;
    }

    private void endBurst(String why, int balls) {
        double firstToLast = ms(lastBallNanos - firstBallNanos);
        log("BURST_DONE,t_ms=%.1f,balls=%d,first_to_last_ms=%.1f,intervals_ms=%s,settings=[%s],reason=%s",
                tOn(), balls, firstToLast, intervalsMs, settingsUsed, why);
        lastShotSummary = String.format(Locale.US, "%d balls, first->last %.1f ms", balls, firstToLast);
        lastShotIntervals = intervalsMs.toString();
        lastShotSettings = settingsUsed.toString();
    }

    private static double round1(double v) { return Math.round(v * 10) / 10.0; }
    private static double ms(long nanos)   { return nanos / 1e6; }
    private double tOn() { return onNanos < 0 ? 0 : ms(nowNanos - onNanos); }
    private void log(String fmt, Object... args) {
        if (LOGCAT) Log.d(LOG_TAG, String.format(Locale.US, fmt, args));
    }

    private void setPower(double p) {
        power = p;
        if (left != null)  left.setPower(p);
        if (right != null) right.setPower(p);
    }

    public void telemetry() {
        telemetry.addData("Outtake Target / Ramp RPM", "%.0f / %.0f", baseSetting, setting);
        telemetry.addData("Actual RPM (" + ENCODER_NAME + ")", "%.0f", rpm);
        telemetry.addData("Error RPM", "%.0f", baseSetting > 0 ? setting - rpm : 0);
        telemetry.addData("Outtake Power", "%.3f", power);
        telemetry.addData("Prefire Boost", "%.3f", getPrefireBoost());
        telemetry.addData("kS / kF / kP / kI", "%.3f / %.6f / %.6f / %.6f", kS, kF, kP, kI);
        telemetry.addData("Outtake Amps / Normal", "%.2f / %.2f", amps, baselineAmps);
        telemetry.addData("Flywheel Ready", ready ? "YES" : "RECOVERING");
        telemetry.addData("Next Ball", "%d of %d", ballIndex + 1, BALL_OFFSETS.length);
        telemetry.addData("Balls Counted (total)", totalBalls);
        telemetry.addData("Last Shot", lastShotSummary);
        telemetry.addData("Last Shot Gaps (ms)", lastShotIntervals);
        telemetry.addData("Last Shot Targets (RPM)", lastShotSettings);
        telemetry.addData("Outtake Motors", OUTTAKE_MOTORS);
        if (noEncoderTimer.seconds() > 1.0)
            telemetry.addLine("!! " + ENCODER_NAME + " reads 0 RPM while powered — check encoder wire/port !!");
    }
}