package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * TURRET LIFT JOYSTICK: drive only the turret lift with a joystick, to test it and find the power it needs.
 *
 * Either controller, LEFT STICK up/down:
 *   push up ....... lift runs UP (toward the flywheel), faster the further you push
 *   push down ..... lift runs backward
 *   let go ........ lift stops and holds (brake)
 * Hold R1 for slow, fine control (30% of the stick).
 * The screen shows the power and the motor speed, so you can see how much the lift needs.
 *
 * Same motor and direction as BioBuzz TeleOp ("turretLift", TURRET_LIFT_REVERSED = true).
 */
@TeleOp(name = "Turret Lift Joystick", group = "Test")
public class TurretLiftJoystick extends LinearOpMode {

    public static boolean TURRET_LIFT_REVERSED = true;   // keep the same as BioBuzzTeleOp
    public static double DEADBAND = 0.05;                // stick noise ignored below this
    public static double SLOW = 0.3;                     // R1 held: max power

    @Override
    public void runOpMode() {
        DcMotorEx lift = hardwareMap.get(DcMotorEx.class, "turretLift");
        lift.setDirection(TURRET_LIFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        lift.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lift.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lift.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        telemetry.addLine("Turret Lift Joystick ready. Press PLAY, then use either LEFT STICK up/down.");
        telemetry.update();
        waitForStart();

        double maxSeen = 0;
        while (opModeIsActive()) {
            // whichever controller's stick is pushed further wins
            double s1 = -gamepad1.left_stick_y, s2 = -gamepad2.left_stick_y;
            double stick = Math.abs(s1) >= Math.abs(s2) ? s1 : s2;
            if (Math.abs(stick) < DEADBAND) stick = 0;

            boolean slow = gamepad1.right_bumper || gamepad2.right_bumper;
            double power = stick * (slow ? SLOW : 1.0);
            lift.setPower(power);
            maxSeen = Math.max(maxSeen, Math.abs(power));

            telemetry.addData("Power", "%+.0f%%%s", power * 100, slow ? "  (slow)" : "");
            telemetry.addData("Direction", power > 0 ? "UP" : power < 0 ? "BACKWARD" : "stopped");
            telemetry.addData("Motor speed", "%.0f ticks/s", lift.getVelocity());
            telemetry.addData("Most power used", "%.0f%%", maxSeen * 100);
            telemetry.update();
        }
        lift.setPower(0);
    }
}
