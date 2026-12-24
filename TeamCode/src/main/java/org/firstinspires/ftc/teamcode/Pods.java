package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * PODS: where the robot is, from the two odometry pods and the Control Hub's own motion sensor.
 *
 * x is forward and y is left, in mm from where reset() was called. Heading is in radians, turning left is +.
 *
 * The pods (60 mm omni wheel + REV Through Bore Encoder) have no names of their own in the Robot Configuration.
 * All eight motor ports are used, so each pod's encoder plugs into the encoder port of a drive motor:
 *   forward pod -> Control Hub encoder port 0      strafe pod -> Expansion Hub encoder port 0
 * The drive motors run without encoders, so nothing else needs those two ports. This class reads whichever left
 * (forward pod) and right (strafe pod) drive motor sits on port 0.
 */
public class Pods {

    // ---------- CHECK THESE ON THE ROBOT with "New Robot Check" (push the robot by hand) ----------
    public static boolean FORWARD_POD_REVERSED = false;  // pushing the robot FORWARD must make x go UP
    public static boolean STRAFE_POD_REVERSED = false;   // pushing the robot LEFT must make y go UP

    // ---------- FROM THE CAD ----------
    static final double MM_PER_TICK = 60.0 * Math.PI / 8192.0;  // 60 mm wheel, 8192 counts per turn
    static final double FORWARD_POD_RIGHT_MM = 100.0;           // forward pod sits this far right of the middle
    static final double STRAFE_POD_FORWARD_MM = 0.0;            // strafe pod is level with the middle, so turning doesn't move it

    public double x, y, heading;
    public double vx, vy;          // speed in the same directions as x and y, mm per second
    public double turnSpeed;       // radians per second, left is +
    public double speedChange;     // how much the speed changed over about the last 0.15 s, mm per second

    private double slowVx, slowVy;
    private final ElapsedTime loop = new ElapsedTime();

    private final IMU imu;  // null if the Robot Configuration has no "imu"
    private final DcMotorEx forwardPod, strafePod;
    private int lastForward, lastStrafe;
    private double lastYaw;

    public Pods(HardwareMap hw, DcMotorEx frontLeft, DcMotorEx backLeft, DcMotorEx frontRight, DcMotorEx backRight) {
        forwardPod = onPortZero(frontLeft, backLeft);
        strafePod = onPortZero(frontRight, backRight);
        imu = hw.tryGet(IMU.class, "imu");
        if (imu != null) {
            // The hub lies flat with its logo up. Only the heading is used, so which way the USB port points doesn't matter.
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.UP, RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        }
        reset();
    }

    private static DcMotorEx onPortZero(DcMotorEx front, DcMotorEx back) {
        return back.getPortNumber() == 0 ? back : front;
    }

    public boolean hasImu() { return imu != null; }

    /** Here and now becomes x 0, y 0, heading 0. */
    public void reset() {
        if (imu != null) imu.resetYaw();
        x = y = heading = lastYaw = 0;
        vx = vy = turnSpeed = speedChange = slowVx = slowVy = 0;
        loop.reset();
        lastForward = forwardPod.getCurrentPosition();
        lastStrafe = strafePod.getCurrentPosition();
    }

    /** Call once per loop. */
    public void update() {
        double yaw = imu == null ? 0 : imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double turned = wrap(yaw - lastYaw);
        lastYaw = yaw;

        int f = forwardPod.getCurrentPosition(), s = strafePod.getCurrentPosition();
        double df = (f - lastForward) * MM_PER_TICK * (FORWARD_POD_REVERSED ? -1 : 1);
        double ds = (s - lastStrafe) * MM_PER_TICK * (STRAFE_POD_REVERSED ? -1 : 1);
        lastForward = f;
        lastStrafe = s;

        // Turning alone also rolls a pod that isn't in the middle: take that part out.
        df -= FORWARD_POD_RIGHT_MM * turned;
        ds -= STRAFE_POD_FORWARD_MM * turned;

        double mid = heading + turned / 2;
        double dx = df * Math.cos(mid) - ds * Math.sin(mid), dy = df * Math.sin(mid) + ds * Math.cos(mid);
        x += dx;
        y += dy;
        heading = wrap(heading + turned);

        double dt = Math.max(loop.seconds(), 0.001);
        loop.reset();
        double quick = dt / (dt + 0.03), slow = dt / (dt + 0.15);
        vx += quick * (dx / dt - vx);
        vy += quick * (dy / dt - vy);
        turnSpeed += quick * (turned / dt - turnSpeed);
        slowVx += slow * (vx - slowVx);
        slowVy += slow * (vy - slowVy);
        speedChange = Math.hypot(vx - slowVx, vy - slowVy);
    }

    static double wrap(double a) {
        while (a > Math.PI) a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}
