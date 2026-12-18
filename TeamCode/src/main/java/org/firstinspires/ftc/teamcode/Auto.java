package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * AUTO: get off the wall, strafe left, then back up partway into the human player zone.
 *
 * BACKUP OPTION: the main auto is now "Pedro Auto" (PedroAuto.java), which uses Pedro Pathing
 * and the Pinpoint odometry. This timed version needs no sensors, so keep it for when the
 * Pinpoint isn't working or Pedro isn't tuned yet. Shown on the Driver Hub as "Auto (Timed backup)".
 *
 * File must be named Auto.java and live in:
 *   TeamCode/src/main/java/org/firstinspires/ftc/teamcode/
 *
 *   Step 1: drive FORWARD off the wall
 *   Step 2: strafe LEFT
 *   Step 3: back up only PARTWAY, so the robot ends OFF the wall (needed for the point)
 *
 * It is TIMED (no encoders), so distances depend on battery charge.
 * Test on the practice field and adjust the numbers below.
 *
 * Uses the same drive motor names and directions as "Mecanum Drive (PS5)".
 * After it finishes, the Driver Station automatically loads "Mecanum Drive (PS5)".
 */
@Configurable // the timings below can be changed live in Panels (http://192.168.43.1:8001)
@Autonomous(name = "Auto (Timed backup)", group = "Auto", preselectTeleOp = "Mecanum Drive (PS5)")
public class Auto extends LinearOpMode {

    // ---------- TUNE THESE ON THE PRACTICE FIELD (or live in Panels) ----------
    public static double START_DELAY_SEC = 0.0;  // wait before moving (to stay out of a partner's way)

    // Step 1: forward, off the wall
    public static double OFF_WALL_POWER  = 0.4;
    public static double OFF_WALL_SEC    = 0.7;  // was 0.4, +0.3 after testing

    // Step 2: strafe left
    public static double STRAFE_POWER    = 0.5;  // strafing is slower than driving, so a bit more power
    public static double STRAFE_LEFT_SEC = 0.8;  // was 0.5, needed more left after testing

    // Step 3: back up partway into the human player zone
    public static double ZONE_POWER      = 0.4;
    public static double ZONE_SEC        = 0.35; // was 0.8, which ended back ON the wall (no point); only back up about halfway
    // -1 = BACK toward the wall (zone is against the wall). Change to 1 if the zone is in FRONT of you.
    public static int    ZONE_DIRECTION  = -1;

    public static double PAUSE_SEC       = 0.2;  // short stop between moves so they don't blend together

    private DcMotorEx frontLeft, backLeft, frontRight, backRight;

    @Override
    public void runOpMode() {
        frontLeft  = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft   = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight  = hardwareMap.get(DcMotorEx.class, "backRight");

        // Same directions as the TeleOp, so forward and left mean the same thing.
        frontLeft.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.REVERSE);

        for (DcMotorEx m : new DcMotorEx[]{frontLeft, backLeft, frontRight, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE); // stop sharply between moves
        }

        telemetry.addLine("Auto ready: off wall -> strafe left -> back up partway. Press PLAY.");
        telemetry.update();

        waitForStart();

        pause("Waiting to start", START_DELAY_SEC);

        // Step 1: forward off the wall
        move("1: Forward off the wall", OFF_WALL_POWER, 0, OFF_WALL_SEC);
        pause("Pause", PAUSE_SEC);

        // Step 2: strafe left (negative strafe = left, same as the left stick)
        move("2: Strafing left", 0, -STRAFE_POWER, STRAFE_LEFT_SEC);
        pause("Pause", PAUSE_SEC);

        // Step 3: back up partway (stays off the wall)
        move("3: Backing up partway", ZONE_DIRECTION * ZONE_POWER, 0, ZONE_SEC);

        stopDrive();
        telemetry.addLine("Done. Parked off the wall.");
        telemetry.update();

        // Stay stopped until the auto period ends.
        while (opModeIsActive()) {
            idle();
        }
    }

    /**
     * Drive for a number of seconds.
     *   drive:  + forward, - backward
     *   strafe: + right,   - left
     * Uses the same mecanum math as the TeleOp.
     */
    private void move(String label, double drive, double strafe, double seconds) {
        double denominator = Math.max(Math.abs(drive) + Math.abs(strafe), 1.0);
        frontLeft.setPower((drive + strafe) / denominator);
        backLeft.setPower((drive - strafe) / denominator);
        frontRight.setPower((drive - strafe) / denominator);
        backRight.setPower((drive + strafe) / denominator);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addLine(label);
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.update();
        }
        stopDrive();
    }

    /** Stand still for a number of seconds. */
    private void pause(String label, double seconds) {
        stopDrive();
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            telemetry.addLine(label);
            telemetry.addData("Time", "%.1f / %.1f s", timer.seconds(), seconds);
            telemetry.update();
        }
    }

    private void stopDrive() {
        frontLeft.setPower(0);
        backLeft.setPower(0);
        frontRight.setPower(0);
        backRight.setPower(0);
    }
}