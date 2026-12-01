package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class Scoring {

    public static double INTAKE_START_RPM = 1600;
    public static double INTAKE_MIN_RPM   = 697;
    public static double INTAKE_MAX_RPM   = 1967;
    public static double INTAKE_STEP_RPM  = 50;

    public static double OUTTAKE_START_RPM = 3000;
    public static double OUTTAKE_MIN_RPM   = 1000;
    public static double OUTTAKE_MAX_RPM   = 5400;
    public static double OUTTAKE_STEP_RPM  = 50;

    public final IntakeSubsystem intake;
    public final IntakeFSM intakeFSM;
    public final ShooterSubsystem shooter;
    public final ShootFSM shootFSM;

    private final Telemetry telemetry;

    private boolean intakeOn = false;
    private boolean outtakeOn = false;
    private double intakeRPM = INTAKE_START_RPM;
    private double outtakeRPM = OUTTAKE_START_RPM;

    private boolean prevTri, prevX, prevUp, prevDown, prevRight, prevLeft, prevR2, prevSquare, prevCircle;

    public Scoring(HardwareMap hw, Telemetry telemetry) {
        this.telemetry = telemetry;
        intake    = new IntakeSubsystem(hw, telemetry);
        intakeFSM = new IntakeFSM(intake);
        shooter   = new ShooterSubsystem(hw, telemetry);
        shootFSM  = new ShootFSM(shooter, intakeFSM);
    }

    public void init() {
        intake.init();
        shooter.init();
        intakeRPM  = INTAKE_START_RPM;
        outtakeRPM = OUTTAKE_START_RPM;
    }

    public double getIntakeRPM()  { return intakeRPM; }
    public double getOuttakeRPM() { return outtakeRPM; }

    public void update(Gamepad gp) {
        if (gp.triangle && !prevTri) intakeOn = true;
        if (gp.cross    && !prevX)   intakeOn = false;

        if (gp.dpad_up    && !prevUp)    intakeRPM  += INTAKE_STEP_RPM;
        if (gp.dpad_down  && !prevDown)  intakeRPM  -= INTAKE_STEP_RPM;
        if (gp.dpad_right && !prevRight) outtakeRPM += OUTTAKE_STEP_RPM;
        if (gp.dpad_left  && !prevLeft)  outtakeRPM -= OUTTAKE_STEP_RPM;
        intakeRPM  = Range.clip(intakeRPM,  INTAKE_MIN_RPM,  INTAKE_MAX_RPM);
        outtakeRPM = Range.clip(outtakeRPM, OUTTAKE_MIN_RPM, OUTTAKE_MAX_RPM);

        if (gp.square && !prevSquare) outtakeOn = true;
        if (gp.circle && !prevCircle) {
            outtakeOn = false;
            shootFSM.cancel();
        }

        boolean r2 = gp.right_trigger > 0.5;
        if (r2 && !prevR2) {
            if (shootFSM.isBusy()) shootFSM.cancel();
            else shootFSM.start();
        }

        prevTri = gp.triangle; prevX = gp.cross;
        prevUp = gp.dpad_up; prevDown = gp.dpad_down;
        prevRight = gp.dpad_right; prevLeft = gp.dpad_left;
        prevR2 = r2; prevSquare = gp.square; prevCircle = gp.circle;

        intakeFSM.setIntakeRPM(intakeRPM);
        shooter.setTargetRPM((shootFSM.isBusy() || outtakeOn) ? outtakeRPM : 0);

        if (!shootFSM.isBusy()) {
            if (intakeOn) intakeFSM.startIntake();
            else          intakeFSM.stop();
        }

        shootFSM.update();
        intakeFSM.update();
        shooter.update();
    }

    public void stop() {
        shootFSM.cancel();
        intakeFSM.stop();
        intakeFSM.update();
        shooter.stop();
    }

    public void telemetry() {
        telemetry.addData("Intake On", intakeOn);
        telemetry.addData("Intake RPM (set)", "%.0f", intakeRPM);
        telemetry.addData("Outtake Target RPM (set)", "%.0f", outtakeRPM);
        telemetry.addData("Outtake On", outtakeOn);
        shootFSM.telemetry(telemetry);
        intakeFSM.telemetry(telemetry);
        intake.telemetry();
        shooter.telemetry();
    }
}