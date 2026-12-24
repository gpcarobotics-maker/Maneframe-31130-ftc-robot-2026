package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * AIM: where the raised goal (our HIVE's upper CELL) is, and what the turret and flywheel must do to hit it, also while driving.
 *
 * 1. The Limelight on the turret sees the goal's AprilTags. Their height is known, so how far UP they appear gives the distance.
 * 2. That spot is remembered in the pods' coordinates, so the aim keeps working for a moment when the tags are out of sight.
 * 3. While the robot moves, the ball keeps the robot's speed. So it aims at a point shifted back by speed x flight time.
 *
 * ALL shot numbers come from the CAD's simulation, NOT from real shots. Tune the tables standing still first.
 * CHECK: with auto-aim on, drive around slowly. "Goal at" on the screen must stay about the same. If it wanders, a pod is
 * reversed (Pods.java) or CAMERA_UP_DEG is wrong.
 */
public class Aim {

    // ================= TUNE =================
    // Distance in mm, turret's middle to the goal's opening (flat on the floor). RPM at the grip wheels. SEC = time in the air.
    public static double[] POLLEN_MM  = {1000, 1250, 1500, 1750, 2000, 2250, 2500, 3000};
    public static double[] POLLEN_RPM = {2560, 2520, 2610, 2730, 2760, 2890, 3040, 3330};
    public static double[] POLLEN_SEC = {0.35, 0.47, 0.57, 0.66, 0.75, 0.83, 0.90, 1.04};
    public static double[] NECTAR_MM  = {1250, 1500, 1750, 2000, 2250};
    public static double[] NECTAR_RPM = {3880, 3860, 3780, 3920, 3990};
    public static double[] NECTAR_SEC = {0.37, 0.44, 0.52, 0.62, 0.75};
    public static double LEAD = 0.97;                    // part of the robot's speed the ball still has on average (air slows it a little)
    public static double POLLEN_MAX_SPEED = 1000;        // mm/s: doesn't feed while driving faster than this. Start testing at 300
    public static double NECTAR_MAX_SPEED = 600;
    public static double MAX_SPEED_CHANGE = 150;         // mm/s: doesn't feed while speeding up, braking or being hit
    public static double GOAL_MEMORY_SEC = 1.5;          // no tags for this long = goal lost (or the HIVE tipped): stop feeding
    public static double LOOK_AHEAD_SEC = 0.04;          // sensors and motors are this late
    public static double CAMERA_UP_DEG = 25;             // how far the camera looks up. If the distance on the screen is wrong, change this
    public static double CAMERA_LATENCY_SEC = 0.015;     // on top of what the camera reports itself

    // ================= FROM THE CAD (mm) =================
    static final double TAG_HEIGHT = 1261, CAMERA_HEIGHT = 338;   // middle of the raised CELL's four tags, and the lens, above the TILES
    static final double CAMERA_FORWARD = 139;                     // lens in front of the turret's axis
    static final double TURRET_FORWARD = 30;                      // turret's axis in front of the robot's middle
    static final double MIN_MM = 900, MAX_MM = 3300;              // farther or closer than this isn't the raised CELL

    // Results of update()
    public boolean possible;       // the goal is known and this ball can reach it from here
    public double turretDeg;       // where the turret must point (0 = robot's front, left is +)
    public double turretRate;      // how fast that angle changes, degrees per second
    public double rpm;             // flywheel speed for this shot
    public double distance;        // to the goal now, mm
    public String why = "goal not seen yet";

    private boolean known = false;
    private double goalX, goalY;                         // in the pods' coordinates
    private int jumps = 0;
    private final ElapsedTime sinceSeen = new ElapsedTime();
    private double lastDeg;
    private final ElapsedTime sinceUpdate = new ElapsedTime();

    // Where the robot and turret were during the last loops: a picture is always a little old.
    private static final int N = 64;
    private final double[] hx = new double[N], hy = new double[N], hh = new double[N], hd = new double[N], ht = new double[N];
    private int count = 0;
    private final ElapsedTime clock = new ElapsedTime();

    /** Forget the goal, for example after the pods were reset. */
    public void clear() { known = false; possible = false; jumps = 0; count = 0; why = "goal not seen yet"; }

    /** Call once per loop, after the pods and the turret angle were read. */
    public void remember(Pods p, double turretDegNow) {
        int i = count++ % N;
        hx[i] = p.x; hy[i] = p.y; hh[i] = p.heading; hd[i] = turretDegNow; ht[i] = clock.seconds();
    }

    /** The camera saw our tags: middle of the group, degrees right of and above the camera's middle, taken ageSec ago. */
    public void seen(double rightDeg, double upDeg, int tags, double ageSec) {
        if (count == 0) return;
        // turn the camera's view into a direction: the camera itself looks up
        double tx = Math.tan(Math.toRadians(rightDeg)), ty = Math.tan(Math.toRadians(upDeg)), up = Math.toRadians(CAMERA_UP_DEG);
        double ahead = Math.cos(up) - ty * Math.sin(up), rise = Math.sin(up) + ty * Math.cos(up);
        double slope = rise / Math.hypot(ahead, tx);
        if (ahead <= 0 || slope <= 0.05) return;
        double range = (TAG_HEIGHT - CAMERA_HEIGHT) / slope, left = -Math.atan2(tx, ahead);

        double when = clock.seconds() - ageSec - CAMERA_LATENCY_SEC;
        int i = (count - 1) % N;
        for (int k = 1; k < Math.min(count, N) && ht[i] > when; k++) i = (i + N - 1) % N;
        double t = hh[i] + Math.toRadians(hd[i]);
        double ax = hx[i] + TURRET_FORWARD * Math.cos(hh[i]), ay = hy[i] + TURRET_FORWARD * Math.sin(hh[i]);
        double gx = ax + CAMERA_FORWARD * Math.cos(t) + range * Math.cos(t + left);
        double gy = ay + CAMERA_FORWARD * Math.sin(t) + range * Math.sin(t + left);
        double d = Math.hypot(gx - ax, gy - ay);
        if (d < MIN_MM || d > MAX_MM) return;

        if (!known || sinceSeen.seconds() > GOAL_MEMORY_SEC) {
            goalX = gx; goalY = gy; known = true; jumps = 0;
        } else if (Math.hypot(gx - goalX, gy - goalY) > 400) {   // one wild picture is ignored, five in a row are believed
            if (++jumps < 5) return;
            goalX = gx; goalY = gy; jumps = 0;
        } else {
            double part = 0.05 * Math.min(tags, 4);
            goalX += part * (gx - goalX);
            goalY += part * (gy - goalY);
            jumps = 0;
        }
        sinceSeen.reset();
    }

    /** Works out the shot for this moment. */
    public void update(Pods p, boolean nectar) {
        double dt = sinceUpdate.seconds();
        sinceUpdate.reset();
        boolean fresh = known && sinceSeen.seconds() < GOAL_MEMORY_SEC;
        if (!fresh) { possible = false; turretRate = 0; why = known ? "goal lost: looking for the tags" : "goal not seen yet"; return; }

        double h = p.heading + p.turnSpeed * LOOK_AHEAD_SEC;
        double dx = goalX - (p.x + p.vx * LOOK_AHEAD_SEC + TURRET_FORWARD * Math.cos(h));
        double dy = goalY - (p.y + p.vy * LOOK_AHEAD_SEC + TURRET_FORWARD * Math.sin(h));
        distance = Math.hypot(dx, dy);

        double[] mm = nectar ? NECTAR_MM : POLLEN_MM, sec = nectar ? NECTAR_SEC : POLLEN_SEC;
        double ax = dx, ay = dy;
        for (int i = 0; i < 8; i++) {                    // flight time depends on the shifted point, which depends on the flight time
            double t = LEAD * table(mm, sec, Math.hypot(ax, ay));
            ax = dx - p.vx * t;
            ay = dy - p.vy * t;
        }
        double shot = Math.hypot(ax, ay);
        rpm = table(mm, nectar ? NECTAR_RPM : POLLEN_RPM, shot);

        double deg = Math.toDegrees(Pods.wrap(Math.atan2(ay, ax) - h));
        double rate = Pods.wrap(Math.toRadians(deg - lastDeg)) * 180 / Math.PI / Math.max(dt, 0.005);
        lastDeg = deg;
        // smooth, and ignore the jump of the first loop
        turretRate = possible && Math.abs(rate) < 400 ? turretRate + 0.4 * (rate - turretRate) : 0;
        turretDeg = deg;

        double speed = Math.hypot(p.vx, p.vy), max = nectar ? NECTAR_MAX_SPEED : POLLEN_MAX_SPEED;
        possible = true;
        why = Math.abs(deg) > Turret.SOFT_LIMIT_DEG ? "goal is behind the turret's reach: turn the robot"
                : shot > mm[mm.length - 1] + 50 ? "too far"
                : shot < mm[0] - 80 ? "too close"
                : speed > max ? "too fast: slow down"
                : p.speedChange > MAX_SPEED_CHANGE ? "speed still changing"
                : null;
    }

    /** Nothing but the turret and the flywheel stands in the way of a shot. */
    public boolean clearToShoot() { return possible && why == null; }

    public String goalAt() { return known ? String.format("%.0f, %.0f mm", goalX, goalY) : "?"; }

    static double table(double[] x, double[] y, double at) {
        if (at <= x[0]) return y[0];
        int i = 1;
        while (i < x.length - 1 && at > x[i]) i++;
        return at >= x[x.length - 1] ? y[y.length - 1] : y[i - 1] + (at - x[i - 1]) / (x[i] - x[i - 1]) * (y[i] - y[i - 1]);
    }
}
