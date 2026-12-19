package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * MOTOR RAMP TEST: press INIT, then PLAY. No controller needed.
 * The bare motor "testmotor" (Expansion Hub 2, motor port 0, no gearbox) ramps its speed smoothly from 0 up to
 * TARGET_RPM, holds it there (the hub's velocity control keeps the rpm steady), then ramps back down to 0 and stops.
 * Press PLAY again (after STOP + INIT) to repeat.
 *
 * The HD Hex encoder counts 28 ticks per motor turn. A bare HD Hex tops out near 6000 rpm.
 *
 * Make sure the motor is free to spin before you press PLAY.
 * The numbers below can be changed live in Panels (http://192.168.43.1:8001).
 */
@Configurable
@TeleOp(name = "Motor Ramp Test", group = "Test")
public class MotorRampTest extends LinearOpMode {

    public static String MOTOR_NAME = "testmotor";
    public static double TARGET_RPM = 5000;          // bare motor rpm to hold (free speed is about 6000)
    public static double TICKS_PER_REV = 28;         // HD Hex encoder, bare motor
    public static double RAMP_UP_SEC = 3.0;          // 0 -> TARGET_RPM
    public static double HOLD_SEC = 10.0;            // stay at TARGET_RPM
    public static double RAMP_DOWN_SEC = 3.0;        // TARGET_RPM -> 0
    public static boolean REVERSE = true;            // true = the right way for our motor (false spun it backwards)

    @Override
    public void runOpMode() {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, MOTOR_NAME);
        motor.setDirection(REVERSE ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);              // hub holds the speed we ask for
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // coasts to a stop

        telemetry.addLine(String.format("Ready. Press PLAY: %s ramps to %.0f rpm and back to 0.", MOTOR_NAME, TARGET_RPM));
        telemetry.update();
        waitForStart();

        double total = RAMP_UP_SEC + HOLD_SEC + RAMP_DOWN_SEC;
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < total) {
            double t = timer.seconds();
            double frac;
            if (t < RAMP_UP_SEC) frac = t / RAMP_UP_SEC;                                    // going up
            else if (t < RAMP_UP_SEC + HOLD_SEC) frac = 1.0;                                // holding
            else frac = 1.0 - (t - RAMP_UP_SEC - HOLD_SEC) / RAMP_DOWN_SEC;                 // going down
            frac = Math.max(0, Math.min(1, frac));
            double wantRpm = frac * TARGET_RPM;
            motor.setVelocity(wantRpm * TICKS_PER_REV / 60.0);                              // ticks per second

            telemetry.addData("Motor", MOTOR_NAME);
            telemetry.addData("Target rpm", "%.0f", wantRpm);
            telemetry.addData("Actual rpm", "%.0f", motor.getVelocity() * 60.0 / TICKS_PER_REV);
            telemetry.update();
        }
        motor.setPower(0);

        telemetry.addLine("Done: back at 0. Press STOP, then INIT and PLAY to run it again.");
        telemetry.update();
        while (opModeIsActive()) idle();
    }
}
