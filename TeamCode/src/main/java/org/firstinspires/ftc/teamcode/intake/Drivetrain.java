package org.firstinspires.ftc.teamcode.intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

public class Drivetrain {

    public static String FL_NAME = "frontLeft";
    public static String FR_NAME = "frontRight";
    public static String BL_NAME = "backLeft";
    public static String BR_NAME = "backRight";

    public static DcMotorSimple.Direction FL_DIR = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction FR_DIR = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction BL_DIR = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction BR_DIR = DcMotorSimple.Direction.FORWARD;

    public static double DRIVE_SCALE = 0.85;

    private final DcMotor fl, fr, bl, br;

    public Drivetrain(HardwareMap hw) {
        fl = hw.get(DcMotor.class, FL_NAME);
        fr = hw.get(DcMotor.class, FR_NAME);
        bl = hw.get(DcMotor.class, BL_NAME);
        br = hw.get(DcMotor.class, BR_NAME);

        fl.setDirection(FL_DIR);
        fr.setDirection(FR_DIR);
        bl.setDirection(BL_DIR);
        br.setDirection(BR_DIR);

        fl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bl.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        br.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void driveMecanum(double forward, double strafe, double turn) {
        double flPower = forward + strafe + turn;
        double frPower = forward - strafe - turn;
        double blPower = forward - strafe + turn;
        double brPower = forward + strafe - turn;

        double max = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(flPower), Math.abs(frPower)),
                        Math.max(Math.abs(blPower), Math.abs(brPower))
                )
        );

        fl.setPower(Range.clip((flPower / max) * DRIVE_SCALE, -1.0, 1.0));
        fr.setPower(Range.clip((frPower / max) * DRIVE_SCALE, -1.0, 1.0));
        bl.setPower(Range.clip((blPower / max) * DRIVE_SCALE, -1.0, 1.0));
        br.setPower(Range.clip((brPower / max) * DRIVE_SCALE, -1.0, 1.0));
    }

    public void stop() {
        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
    }
}