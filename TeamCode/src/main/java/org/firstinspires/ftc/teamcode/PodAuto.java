package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * AUTO WITH THE ODOMETRY PODS (new robot): the same three moves as "Auto (Timed backup)", but measured, so a low battery
 * doesn't change where the robot ends up. It also holds the robot straight.
 *
 *   Step 1: forward off the wall     Step 2: strafe left     Step 3: back up partway (must end OFF the wall for the point)
 *
 * NOT TESTED ON A ROBOT YET. Before using it: run "New Robot Check", push the robot by hand and make sure x, y and heading
 * go the right way (Pods.java). Until then use "Auto (Timed backup)".
 * It stops by itself if the Control Hub's motion sensor or a pod doesn't answer.
 */
@Autonomous(name = "Auto (Odometry pods)", group = "Auto", preselectTeleOp = "BioBuzz TeleOp")
public class PodAuto extends LinearOpMode {

    // ---------- TUNE THESE ON THE PRACTICE FIELD (inches) ----------
    public static double START_DELAY_SEC = 0.0;
    public static double OFF_WALL_IN = 10;
    public static double STRAFE_LEFT_IN = 18;
    public static double BACK_UP_IN = 4;

    public static double MAX_POWER = 0.45;
    public static double MIN_POWER = 0.12;        // enough to keep it rolling near the end
    public static double KP_PER_MM = 0.004;       // slows down over the last 10 cm or so
    public static double KP_TURN = 1.0;           // power per radian off straight
    public static double CLOSE_ENOUGH_MM = 12;
    public static double STEP_TIMEOUT_SEC = 3.0;  // give up on a step after this long

    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private Pods pods;
    private String problem = null;

    @Override
    public void runOpMode() {
        frontLeft  = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft   = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight  = hardwareMap.get(DcMotorEx.class, "backRight");
        frontLeft.setDirection(BioBuzzTeleOp.FRONT_LEFT_DIR);
        backLeft.setDirection(BioBuzzTeleOp.BACK_LEFT_DIR);
        frontRight.setDirection(BioBuzzTeleOp.FRONT_RIGHT_DIR);
        backRight.setDirection(BioBuzzTeleOp.BACK_RIGHT_DIR);
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, backLeft, frontRight, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        pods = new Pods(hardwareMap, frontLeft, backLeft, frontRight, backRight);

        telemetry.addLine(pods.hasImu() ? "Pod auto ready: off wall -> strafe left -> back up partway. Press PLAY."
                : "NO 'imu' IN THE CONFIGURATION: this auto will not move. Use Auto (Timed backup).");
        telemetry.update();
        waitForStart();
        if (!pods.hasImu()) return;

        sleep((long) (START_DELAY_SEC * 1000));
        pods.reset();

        double in = 25.4;
        goTo("1: Forward off the wall", OFF_WALL_IN * in, 0);
        goTo("2: Strafing left", OFF_WALL_IN * in, STRAFE_LEFT_IN * in);
        goTo("3: Backing up partway", (OFF_WALL_IN - BACK_UP_IN) * in, STRAFE_LEFT_IN * in);

        while (opModeIsActive()) {
            pods.update();
            show(problem == null ? "Done. Parked off the wall." : problem);
            idle();
        }
    }

    /** Drive in a straight line to a spot (mm from the start, x forward, y left), keeping the robot straight. */
    private void goTo(String label, double x, double y) {
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime sinceCloser = new ElapsedTime();
        double best = Double.MAX_VALUE;
        while (opModeIsActive() && problem == null) {
            pods.update();
            double ex = x - pods.x, ey = y - pods.y;
            double left = Math.hypot(ex, ey);
            if (left < CLOSE_ENOUGH_MM || timer.seconds() > STEP_TIMEOUT_SEC) break;

            // Getting no closer means blocked, a pod that doesn't count, or a pod that counts backward: stop for good.
            if (left < best - 5) { best = left; sinceCloser.reset(); }
            if (sinceCloser.seconds() > 1.0) {
                problem = "STOPPED in step " + label + ": not getting closer. Blocked, or check the pods.";
                break;
            }

            double p = Math.min(MAX_POWER, Math.max(MIN_POWER, left * KP_PER_MM));
            double h = pods.heading;
            double forward = p * (ex * Math.cos(h) + ey * Math.sin(h)) / left;
            double strafeRight = -p * (ey * Math.cos(h) - ex * Math.sin(h)) / left;
            double turnRight = Math.max(-0.3, Math.min(0.3, KP_TURN * h));   // turned left = turn right again
            setDrive(forward, strafeRight, turnRight);
            show(label);
        }
        setDrive(0, 0, 0);
        ElapsedTime rest = new ElapsedTime();
        while (opModeIsActive() && rest.seconds() < 0.2) pods.update();
    }

    private void setDrive(double y, double x, double rx) {
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower((y + x + rx) / d);
        backLeft.setPower((y - x + rx) / d);
        frontRight.setPower((y - x - rx) / d);
        backRight.setPower((y + x - rx) / d);
    }

    private void show(String label) {
        telemetry.addLine(label);
        telemetry.addData("Position", "forward %.1f in, left %.1f in, heading %.0f deg",
                pods.x / 25.4, pods.y / 25.4, Math.toDegrees(pods.heading));
        telemetry.update();
    }
}
