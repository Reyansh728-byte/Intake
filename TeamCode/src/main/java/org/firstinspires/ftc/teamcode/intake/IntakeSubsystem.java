package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class IntakeSubsystem {

    // Keep false for a manual gate so the code never looks for a servo in hardware config
    public static boolean USE_GATE = false;

    public static double gateDownPos = 0.0;
    public static double gateUpPos = 0.35;

    private final DcMotorEx intake;
    private final Servo gate;
    private final Telemetry telemetry;

    private double intakePower = 0.0;
    private double lastAmps = 0.0;
    private boolean gateIsUp = false;

    public IntakeSubsystem(HardwareMap hw, Telemetry telemetry) {
        this.telemetry = telemetry;

        intake = hw.get(DcMotorEx.class, "intake");
        gate = USE_GATE ? hw.get(Servo.class, "ballStopper") : null;

        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void init() {
        gateDown();
        setPower(0);
    }

    public void setPower(double p) {
        intakePower = p;
        intake.setPower(p);
    }

    public void gateUp() {
        if (gate != null) gate.setPosition(gateUpPos);
        gateIsUp = true;
    }

    public void gateDown() {
        if (gate != null) gate.setPosition(gateDownPos);
        gateIsUp = false;
    }

    public boolean isGateUp() { return gateIsUp; }
    public double getGatePos() { return gate != null ? gate.getPosition() : -1; }
    public double getIntakePower() { return intakePower; }
    public double getLastAmps() { return lastAmps; }

    public double readCurrentAmps() {
        lastAmps = intake.getCurrent(CurrentUnit.AMPS);
        return lastAmps;
    }

    public void telemetry() {
        telemetry.addData("Intake Power", "%.2f", intakePower);
        telemetry.addData("Intake Amps", "%.2f", lastAmps);
        telemetry.addData("Gate", gate == null ? "MANUAL" : (gateIsUp ? "UP" : "DOWN"));
    }
}