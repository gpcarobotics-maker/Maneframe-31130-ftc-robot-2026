package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * MOTOR RAMP TEST: press INIT, then PLAY. No controller needed.
 * The motor "testmotor" (Expansion Hub 2, motor port 0) ramps smoothly from 0 up to 100% power,
 * holds, then ramps back down to 0 and stops. Press PLAY again (after STOP + INIT) to repeat.
 *
 * Make sure the motor (and whatever it drives) is free to spin before you press PLAY.
 * The numbers below can be changed live in Panels (http://192.168.43.1:8001).
 */
@Configurable
@TeleOp(name = "Motor Ramp Test", group = "Test")
public class MotorRampTest extends LinearOpMode {

    public static String MOTOR_NAME = "testmotor";
    public static double RAMP_UP_SEC = 3.0;     // 0 -> 100%
    public static double HOLD_SEC = 1.0;        // stay at 100%
    public static double RAMP_DOWN_SEC = 3.0;   // 100% -> 0
    public static double MAX_POWER = 1.0;       // 1.0 = 100%
    public static boolean REVERSE = true;       // true = the right way for our motor (false spun it backwards)

    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(REVERSE ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // coasts to a stop

        telemetry.addLine("Ready. Press PLAY: " + MOTOR_NAME + " ramps 0 -> 100% -> 0.");
        telemetry.update();
        waitForStart();

        double total = RAMP_UP_SEC + HOLD_SEC + RAMP_DOWN_SEC;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < total) {
            double t = timer.seconds();
            double power;
            if (t < RAMP_UP_SEC) power = t / RAMP_UP_SEC;                                  // going up
            else if (t < RAMP_UP_SEC + HOLD_SEC) power = 1.0;                              // holding
            else power = 1.0 - (t - RAMP_UP_SEC - HOLD_SEC) / RAMP_DOWN_SEC;               // going down
            power = Math.max(0, Math.min(1, power)) * MAX_POWER;
            motor.setPower(power);

            telemetry.addData("Motor", MOTOR_NAME);
            telemetry.addData("Power", "%.0f%%", power * 100);
            telemetry.addData("Encoder ticks/s", "%.0f", motor.getVelocity());
            telemetry.update();
        }
        motor.setPower(0);

        telemetry.addLine("Done: back at 0. Press STOP, then INIT and PLAY to run it again.");
        telemetry.update();
        while (opModeIsActive()) idle();
    }
}
