package org.firstinspires.ftc.teamcode;

import static com.pedropathing.api.Paths.line;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.PanelsDraw;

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
 * PANELS: open http://192.168.43.1:8001 on a laptop on the robot's Wi-Fi. The Telemetry tab shows
 * the same lines as the Driver Hub, the Field tab draws the robot, and the distances below can be
 * changed live in the Configurables tab (they apply the next time you press INIT).
 *
 * The timed auto is still there as "Auto (Timed backup)". Use it if the Pinpoint isn't working
 * or Pedro isn't tuned yet. This OpMode will not move until Constants.TUNED is true.
 *
 * After it finishes, the Driver Station automatically loads "Mecanum Drive (PS5)".
 */
@Configurable
@Autonomous(name = "Pedro Auto", group = "Auto", preselectTeleOp = "Mecanum Drive (PS5)")
public class PedroAuto extends LinearOpMode {

    // ---------- TUNE THESE ON THE PRACTICE FIELD (inches), or live in Panels ----------
    public static double START_DELAY_SEC  = 0.0; // wait before moving (to stay out of a partner's way)
    public static double OFF_WALL_IN      = 10;  // step 1: forward off the wall
    public static double STRAFE_LEFT_IN   = 18;  // step 2: strafe left
    public static double BACK_UP_IN       = 4;   // step 3: back up partway (must stay off the wall)
    public static double STEP_TIMEOUT_SEC = 3.0; // give up on a step if it takes longer than this

    private Follower follower;
    private TelemetryManager panels;

    @Override
    public void runOpMode() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();

        if (!Constants.TUNED) {
            panels.addLine("Pedro is NOT tuned yet, so this auto will not move.");
            panels.addLine("Run the Pedro tuners (see pedro/Tuning.java), paste the results");
            panels.addLine("into pedro/Constants.java and set TUNED = true.");
            panels.addLine("For matches, use \"Auto (Timed backup)\".");
            panels.update(telemetry);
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

        panels.addLine("Pedro Auto ready: off wall -> strafe left -> back up partway. Press PLAY.");
        panels.addData("Distances (in)", String.format("%.1f / %.1f / %.1f", OFF_WALL_IN, STRAFE_LEFT_IN, BACK_UP_IN));
        panels.update(telemetry);

        waitForStart();
        follower.setPose(start);

        waitSeconds("Waiting to start", START_DELAY_SEC);

        runPath("1: Forward off the wall", toOffWall);
        runPath("2: Strafing left", toStrafed);
        runPath("3: Backing up partway", toParked);

        follower.stop();

        // Stay stopped until the auto period ends, still showing where the robot is.
        while (opModeIsActive()) {
            follower.update();
            show("Done. Parked off the wall.", null);
        }
    }

    /** Follow one path until it finishes, the timeout passes, or the auto is stopped. */
    private void runPath(String label, Path path) {
        follower.follow(path);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && timer.seconds() < STEP_TIMEOUT_SEC) {
            follower.update();
            show(label, timer);
        }
    }

    /** Stand still for a number of seconds. */
    private void waitSeconds(String label, double seconds) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < seconds) {
            follower.update();
            show(label, timer);
        }
    }

    /** Same lines on the Driver Hub and in Panels, plus the robot on the Panels field. */
    private void show(String label, ElapsedTime timer) {
        Pose pose = follower.pose();
        panels.addLine(label);
        panels.addData("x (in)", String.format("%.1f", pose.x()));
        panels.addData("y (in)", String.format("%.1f", pose.y()));
        panels.addData("heading (deg)", String.format("%.1f", Math.toDegrees(pose.heading())));
        if (timer != null) {
            panels.addData("Time", String.format("%.1f s", timer.seconds()));
        }
        panels.update(telemetry);

        PanelsDraw.robot(pose, "#3F51B5");
        PanelsDraw.update();
    }
}
