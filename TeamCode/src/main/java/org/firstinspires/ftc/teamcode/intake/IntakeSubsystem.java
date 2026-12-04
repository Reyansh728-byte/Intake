package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class IntakeSubsystem {

    // ---------------- hardware & speed limits ----------------
    public static String INTAKE_NAME = "intake";
    public static DcMotorSimple.Direction INTAKE_DIR = DcMotorSimple.Direction.REVERSE; // flipped from FORWARD
    public static double TICKS_PER_REV = 28.0;
    public static double GEAR_RATIO = 1.0;

    // High intake speeds & caps
    public static double INTAKE_RPM = 2800;
    public static double TRANSFER_INTAKE_RPM = 3000;
    public static double MAX_INTAKE_RPM = 3500;
    public static double MAX_INTAKE_POWER = 1.0;

    public static double kF = 1.0 / 3200.0;
    public static double kP = 0.0002;

    // ---------------- optional gate servo ----------------
    public static boolean USE_GATE = false;
    public static String GATE_SERVO_NAME = "ballStopper";
    public static double GATE_DOWN_POS = 0.2; // closed / holding balls
    public static double GATE_UP_POS = 0.8;   // open / clear to shoot

    private final DcMotorEx motor;
    private final Servo gateServo;
    private final Telemetry telemetry;

    private double targetRpm = 0;
    private double power = 0;
    private boolean gateUp = false;

    public IntakeSubsystem(HardwareMap hw, Telemetry telemetry) {
        this.telemetry = telemetry;
        this.motor = hw.get(DcMotorEx.class, INTAKE_NAME);
        this.motor.setDirection(INTAKE_DIR);
        this.motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        this.motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        this.gateServo = USE_GATE ? hw.get(Servo.class, GATE_SERVO_NAME) : null;
    }

    public void init() {
        targetRpm = 0;
        power = 0;
        motor.setPower(0);
        gateDown();
    }

    public void start() {
        setTargetRPM(INTAKE_RPM);
    }

    public void stop() {
        targetRpm = 0;
        power = 0;
        motor.setPower(0);
    }

    public void setPower(double p) {
        double clipped = Range.clip(p, -MAX_INTAKE_POWER, MAX_INTAKE_POWER);
        if (Math.abs(clipped) < 1e-6) {
            stop();
            return;
        }
        this.power = clipped;
        this.targetRpm = clipped * MAX_INTAKE_RPM;
        this.motor.setPower(clipped);
    }

    public void setTargetRPM(double rpm) {
        this.targetRpm = Range.clip(rpm, 0.0, MAX_INTAKE_RPM);
    }

    public double getTargetRPM() {
        return targetRpm;
    }

    public double getRPM() {
        return motor.getVelocity() / TICKS_PER_REV * 60.0 * GEAR_RATIO;
    }

    public void gateUp() {
        gateUp = true;
        if (gateServo != null) {
            gateServo.setPosition(GATE_UP_POS);
        }
    }

    public void gateDown() {
        gateUp = false;
        if (gateServo != null) {
            gateServo.setPosition(GATE_DOWN_POS);
        }
    }

    public boolean isGateUp() {
        return gateUp;
    }

    public void update() {
        double clampedTarget = Range.clip(targetRpm, 0.0, MAX_INTAKE_RPM);
        if (clampedTarget <= 0) {
            power = 0;
            motor.setPower(0);
            return;
        }
        double actualRpm = Math.abs(getRPM());
        double err = clampedTarget - actualRpm;
        double rawPower = (kF * clampedTarget) + (kP * err);
        power = Range.clip(rawPower, -MAX_INTAKE_POWER, MAX_INTAKE_POWER);
        motor.setPower(power);
    }

    public void telemetry() {
        telemetry.addData("Intake Target / Actual RPM", "%.0f / %.0f", targetRpm, getRPM());
        telemetry.addData("Intake Power", "%.3f", power);
        telemetry.addData("Gate State", gateUp ? "UP" : "DOWN");
    }
}