package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * MOTOR RAMP TEST: spins one motor smoothly from 0 up to 100% power, then back down to 0.
 *
 * Controller 1:
 *   D-pad left / right ... pick the motor (works before and after PLAY, only while it's stopped)
 *   Cross (X) ............ start one ramp: 0 -> 100% -> 0
 *   Circle (O) ........... stop right away
 *   Triangle ............. reverse direction for the next ramp
 *
 * Make sure the motor (and whatever it drives) is free to spin before you press Cross.
 * Ramp times can be changed live in Panels (http://192.168.43.1:8001).
 */
@Configurable
@TeleOp(name = "Motor Ramp Test", group = "Test")
public class MotorRampTest extends LinearOpMode {

    public static double RAMP_UP_SEC = 3.0;     // 0 -> 100%
    public static double HOLD_SEC = 1.0;        // stay at 100%
    public static double RAMP_DOWN_SEC = 3.0;   // 100% -> 0
    public static double MAX_POWER = 1.0;       // 1.0 = 100%

    // "testmotor" = Expansion Hub 2 motor port 0 in the "testmotor" configuration.
    // The rest are the motors in "thefinalconfig" (whichever configuration is active, missing ones show NOT FOUND).
    private static final String[] MOTORS = {
            "testmotor",
            "frontLeft", "backLeft", "frontRight", "backRight",
            "turret", "flywheel", "turretLift", "fixedLift"};

    private int index = 0;           // starts on testmotor
    private DcMotorEx motor;
    private boolean ramping = false;
    private double direction = 1;
    private final ElapsedTime timer = new ElapsedTime();

    @Override
    public void runOpMode() {
        selectMotor(index);

        while (opModeInInit()) {
            pickMotor();
            show(0);
        }

        while (opModeIsActive()) {
            if (!ramping) pickMotor();
            if (!ramping && gamepad1.triangleWasPressed()) direction = -direction;
            if (!ramping && gamepad1.crossWasPressed()) { ramping = true; timer.reset(); }
            if (gamepad1.circleWasPressed()) ramping = false;

            double power = 0;
            if (ramping) {
                double t = timer.seconds();
                if (t < RAMP_UP_SEC) {
                    power = t / RAMP_UP_SEC;
                } else if (t < RAMP_UP_SEC + HOLD_SEC) {
                    power = 1.0;
                } else if (t < RAMP_UP_SEC + HOLD_SEC + RAMP_DOWN_SEC) {
                    power = 1.0 - (t - RAMP_UP_SEC - HOLD_SEC) / RAMP_DOWN_SEC;
                } else {
                    ramping = false;   // done: back at 0
                }
            }
            power = Math.max(0, Math.min(1, power)) * MAX_POWER * direction;
            if (motor != null) motor.setPower(power);
            show(power);
        }
        if (motor != null) motor.setPower(0);
    }

    private void pickMotor() {
        if (gamepad1.dpadRightWasPressed()) selectMotor((index + 1) % MOTORS.length);
        if (gamepad1.dpadLeftWasPressed()) selectMotor((index + MOTORS.length - 1) % MOTORS.length);
    }

    private void selectMotor(int i) {
        if (motor != null) motor.setPower(0);
        index = i;
        try {
            motor = hardwareMap.get(DcMotorEx.class, MOTORS[i]);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // coasts to a stop
        } catch (Exception e) {
            motor = null;   // not in the configuration
        }
    }

    private void show(double power) {
        telemetry.addData("Motor", "%s  (D-pad left/right to change)", MOTORS[index] + (motor == null ? " - NOT FOUND" : ""));
        telemetry.addData("Direction", direction > 0 ? "forward (Triangle to reverse)" : "REVERSE (Triangle to change)");
        telemetry.addData("Power", "%.0f%%", power * 100);
        if (motor != null) telemetry.addData("Encoder ticks/s", "%.0f", motor.getVelocity());
        telemetry.addLine(ramping ? "Ramping... Circle (O) stops it" : "Cross (X) = ramp 0 -> 100% -> 0");
        telemetry.update();
    }
}
