package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/**
 * DRIVE WHEEL TEST: find which drive wheels spin the wrong way. Put the robot on a box, wheels off the ground.
 * Controller 1, hold a button: that ONE wheel should spin so the robot would drive FORWARD.
 *   Square (X) .... front left        Triangle (Y) ... front right
 *   Cross (A) ..... back left         Circle (B) ..... back right
 *   D-pad up ...... all four together (robot should drive straight forward)
 * Uses the exact same motor directions as BioBuzz TeleOp and the timed auto, so whatever spins backward here
 * is backward in those too.
 */
@TeleOp(name = "Drive Wheel Test", group = "Test")
public class DriveWheelTest extends LinearOpMode {
    public static double POWER = 0.3;

    @Override
    public void runOpMode() {
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "frontLeft");
        DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "frontRight");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "backLeft");
        DcMotorEx br = hardwareMap.get(DcMotorEx.class, "backRight");
        fl.setDirection(BioBuzzTeleOp.FRONT_LEFT_DIR);
        fr.setDirection(BioBuzzTeleOp.FRONT_RIGHT_DIR);
        bl.setDirection(BioBuzzTeleOp.BACK_LEFT_DIR);
        br.setDirection(BioBuzzTeleOp.BACK_RIGHT_DIR);
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        telemetry.addLine("Wheels off the ground. Hold Square=FL, Triangle=FR, Cross=BL, Circle=BR, D-pad up = all.");
        telemetry.addLine("Each wheel should spin so the robot would drive FORWARD. Note any that spin backward.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean all = gamepad1.dpad_up;
            fl.setPower(all || gamepad1.square ? POWER : 0);
            fr.setPower(all || gamepad1.triangle ? POWER : 0);
            bl.setPower(all || gamepad1.cross ? POWER : 0);
            br.setPower(all || gamepad1.circle ? POWER : 0);
            telemetry.addLine("Square=FL  Triangle=FR  Cross=BL  Circle=BR  D-pad up=all");
            telemetry.addData("Spinning", (all ? "ALL " : "") + (gamepad1.square ? "front-left " : "") + (gamepad1.triangle ? "front-right " : "")
                    + (gamepad1.cross ? "back-left " : "") + (gamepad1.circle ? "back-right" : ""));
            telemetry.update();
        }
    }
}
