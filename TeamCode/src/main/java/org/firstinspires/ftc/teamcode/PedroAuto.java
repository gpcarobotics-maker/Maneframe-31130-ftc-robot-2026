package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * PEDRO AUTO: the same route as the timed auto, but driven by Pedro Pathing with the Pinpoint
 * odometry, so it goes the same distance on a full or a tired battery.
 *
 *   Step 1: drive FORWARD off the wall
 *   Step 2: strafe LEFT
 *   Step 3: back up only PARTWAY, so the robot ends OFF the wall (needed for the point)
 *
 * Start: the robot's back against the alliance wall, facing the field (same as the timed auto).
 * Positions are in inches from where the robot starts: +x is forward, +y is left.
 *
 * The timed auto is still there as "Auto (Timed backup)". Use it if the Pinpoint isn't working
 * or Pedro isn't tuned yet. This OpMode will not move until Constants.TUNED is true.
 *
 * After it finishes, the Driver Station automatically loads "Mecanum Drive (PS5)".
 */
@Autonomous(name = "Pedro Auto", group = "Auto", preselectTeleOp = "Mecanum Drive (PS5)")
public class PedroAuto extends LinearOpMode {

    // ---------- TUNE THESE ON THE PRACTICE FIELD (inches) ----------
    private static final double START_DELAY_SEC = 0.0; // wait before moving (to stay out of a partner's way)
    private static final double OFF_WALL_IN     = 10;  // step 1: forward off the wall
    private static final double STRAFE_LEFT_IN  = 18;  // step 2: strafe left
    private static final double BACK_UP_IN      = 4;   // step 3: back up partway (must stay off the wall)
    private static final double STEP_TIMEOUT_SEC = 3.0; // give up on a step if it takes longer than this

    private Follower follower;

    @Override
    public void runOpMode() {
        if (!Constants.TUNED) {
            telemetry.addLine("Pedro is NOT tuned yet, so this auto will not move.");
            telemetry.addLine("Run the Pedro tuners (see pedro/Tuning.java), paste the results");
            telemetry.addLine("into pedro/Constants.java and set TUNED = true.");
            telemetry.addLine("For matches, use \"Auto (Timed backup)\".");
            telemetry.update();
            waitForStart();
            while (opModeIsActive()) {
                idle();
            }
            return;
        }

        follower = Constants.create(hardwareMap);

        Pose start   = new Pose(0, 0, 0);
        Pose offWall = new Pose(OFF_WALL_IN, 0, 0);
        Pose strafed = new Pose(OFF_WALL_IN, STRAFE_LEFT_IN, 0);
        Pose parked  = new Pose(OFF_WALL_IN - BACK_UP_IN, STRAFE_LEFT_IN, 0);

        // Heading stays at 0 the whole time: the robot never turns, it only drives and strafes.
        Path toOffWall = line(start, offWall).constant(0);
        Path toStrafed = line(offWall, strafed).constant(0);
        Path toParked  = line(strafed, parked).constant(0);

        follower.setPose(start);

        telemetry.addLine("Pedro Auto ready: off wall -> strafe left -> back up partway. Press PLAY.");
        telemetry.update();

        waitForStart();
        follower.setPose(start);

        waitSeconds("Waiting to start", START_DELAY_SEC);

        runPath("1: Forward off the wall", toOffWall);
        runPath("2: Strafing left", toStrafed);
        runPath("3: Backing up partway", toParked);

        follower.stop();
        telemetry.addLine("Done. Parked off the wall.");
        telemetry.addData("Pose", follower.pose());
        telemetry.update();

        // Stay stopped until the auto period ends.
        while (opModeIsActive()) {
            idle();
        }
    }

    /** Follow one path until it finishes, the timeout passes, or the auto is stopped. */
    private void runPath(String label, Path path) {
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && timer.seconds() < STEP_TIMEOUT_SEC) {
            follower.update();
            telemetry.addLine(label);
            telemetry.addData("Pose", follower.pose());
            telemetry.addData("Time", "%.1f s", timer.seconds());
            telemetry.update();
        }
    }

    /** Stand still for a number of seconds. */
    private void waitSeconds(String label, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            follower.update();
            telemetry.addLine(label);
            telemetry.update();
        }
    }
}
