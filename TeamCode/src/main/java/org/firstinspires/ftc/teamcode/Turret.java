package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * TURRET: turning, soft limits, homing and Limelight aiming.
 *
 * 0 degrees = straight forward, + = turned LEFT (counter-clockwise seen from above).
 * It can't go all the way round: the hard stops are at about +173.6 and -169.3 degrees (the cables need the gap at the back),
 * so the code stops at +/-165.
 *
 * Works without the turret motor too: then fitted() is false and nothing here does anything.
 */
public class Turret {

    // ================= TUNE =================
    public static boolean REVERSED = false;      // + power must turn the turret LEFT. CHECK with "New Robot Check" first
    public static double MAX_POWER = 0.6;
    public static double SOFT_LIMIT_DEG = 165;
    public static double SLOW_ZONE_DEG = 20;     // slows down this close to a limit
    public static double KP = 0.02;              // power per degree when going to an angle
    public static double MIN_POWER = 0.08;       // enough to get it moving
    public static double CLOSE_ENOUGH_DEG = 1.5;
    public static double TRACK_KP = 0.025;       // following a moving goal: power per degree off
    public static double DEG_PER_SEC = 300;      // turret speed at full power, for following a moving goal. Measure it once on the robot
    public static double ON_TARGET_DEG = 2;      // close enough to shoot
    public static double SEARCH_POWER = 0.25;    // auto-aim doesn't know where the goal is: sweeps left and right at this power
    public static double HOME_DEG = 173.3;       // angle where the stop dog presses the home switch (left end, from the CAD). Measure it once on the robot
    public static double HOME_POWER = 0.25;
    public static int LIMELIGHT_PIPELINE = 0;    // must be an AprilTag pipeline (tag size 3.25 in = 82.55 mm)

    // ================= FIXED NUMBERS (from the parts) =================
    // HD Hex encoder 28 counts, UltraPlanetary "3:1" (84/29) and "4:1" (76/21), 20 tooth pinion on the 200 tooth gear
    static final double TICKS_PER_DEG = 28 * (84.0 / 29.0) * (76.0 / 21.0) * (200.0 / 20.0) / 360.0;

    // Kept between Auto and TeleOp, so a restarted OpMode still knows where the turret points.
    private static boolean zeroKnown = false;
    private static double offsetDeg = 0;

    private final DcMotorEx motor;        // null if not in the Robot Configuration
    private final TouchSensor homeSwitch; // null if not in the Robot Configuration
    private final Limelight3A limelight;  // null if not in the Robot Configuration

    private boolean homing = false, toFront = false, homed = false, locked = false;
    private double angle = 0;
    private long lastPicture = 0;
    private boolean onTarget = false;
    private int searchWay = 1;
    private double movedFrom = 0;                          // where the turret was when it last clearly moved
    private final ElapsedTime sinceMoved = new ElapsedTime();
    private final ElapsedTime homingTimer = new ElapsedTime();
    private String status = "", lockedWhy = "";

    public Turret(HardwareMap hw) {
        motor = hw.tryGet(DcMotorEx.class, "turret");
        homeSwitch = hw.tryGet(TouchSensor.class, "turretHome");
        limelight = hw.tryGet(Limelight3A.class, "limelight");
        if (motor != null) {
            motor.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            if (!zeroKnown) setFrontHere();
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            angle = readDeg();
            movedFrom = angle;
        }
    }

    public boolean fitted() { return motor != null; }
    public boolean hasHomeSwitch() { return homeSwitch != null; }
    public boolean homePressed() { return homeSwitch != null && homeSwitch.isPressed(); }
    public double degrees() { return angle; }
    public String status() { return status; }
    /** True while following the goal and pointing at it. */
    public boolean onTarget() { return onTarget; }

    public void startCamera() {
        if (limelight == null || motor == null) return;   // no turret to aim: leave the camera alone
        limelight.pipelineSwitch(LIMELIGHT_PIPELINE);
        limelight.start();
    }

    /** The way the turret points right now becomes 0 degrees. */
    public void setFrontHere() {
        if (motor == null) return;
        setAngleHere(0);
        homed = false;
    }

    private void setAngleHere(double deg) {
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        offsetDeg = deg;
        angle = deg;
        movedFrom = deg;
        sinceMoved.reset();
        zeroKnown = true;
    }

    private double readDeg() { return motor.getCurrentPosition() / TICKS_PER_DEG + offsetDeg; }
    public double readDegrees() { return motor == null ? 0 : readDeg(); }

    /**
     * Call once per loop.
     *   stick      right stick X: right is +
     *   goFront    pressed: turn back to 0 degrees
     *   goHome     pressed: find the home switch, then go back to 0 degrees
     *   aim        turn toward the goal
     *   goal       where the goal is (null or not possible: turn toward this alliance's AprilTags if the camera sees them)
     */
    public void update(double stick, boolean goFront, boolean goHome, boolean aim, boolean redAlliance, Aim goal) {
        onTarget = false;
        if (motor == null) { status = "not in the Robot Configuration"; return; }
        angle = readDeg();
        boolean stickUsed = Math.abs(stick) > 0.1;

        if (goHome) {
            toFront = false;
            if (homeSwitch == null) {
                status = "no home switch: point it forward, stop, and press Triangle during INIT";
            } else {
                homing = true;
                homingTimer.reset();
                sinceMoved.reset();
                movedFrom = angle;
            }
        }
        if (goFront) toFront = true;

        if (homing) { home(stickUsed); return; }

        // If the motor is pushed but the encoder doesn't count, the soft limits can't work: stop and stay stopped.
        if (locked) {
            motor.setPower(0);
            status = "LOCKED: " + lockedWhy + ". Options = try homing again";
            return;
        }

        double power = 0;
        status = homed ? "homed" : "0 = where it pointed when it was zeroed";
        if (stickUsed) {
            toFront = false;
            power = -stick * MAX_POWER;                      // stick right = turret turns right
        } else if (aim) {
            toFront = false;
            power = goal != null && goal.possible ? followPower(goal) : aimPower(redAlliance, goal != null);
        } else if (toFront) {
            power = powerToward(-angle);
            if (power == 0) toFront = false;
        }

        // Soft limits: slow down near +/-165 degrees and never push past them.
        double room = power > 0 ? SOFT_LIMIT_DEG - angle : angle + SOFT_LIMIT_DEG;
        if (power != 0 && room < SLOW_ZONE_DEG) power *= Math.max(0, room / SLOW_ZONE_DEG);
        motor.setPower(power);
        if (stuck(power, 0.2, 0.35)) { locked = true; lockedWhy = "pushed but didn't move. Check its encoder cable"; motor.setPower(0); }
    }

    private void home(boolean stickUsed) {
        status = "homing...";
        if (homeSwitch.isPressed()) {
            motor.setPower(0);
            setAngleHere(HOME_DEG);
            homed = true;
            homing = false;
            locked = false;
            toFront = true;
            return;
        }
        String why = stickUsed ? "stopped by the stick"
                : stuck(HOME_POWER, 0, 0.5) ? "stuck before the switch. If it turned RIGHT, flip Turret.REVERSED"
                : homingTimer.seconds() > 10 ? "took too long" : null;
        if (why == null) {
            motor.setPower(HOME_POWER);                      // turn left to the switch
        } else {
            motor.setPower(0);
            homing = false;
            locked = !stickUsed;
            lockedWhy = "homing " + why;
            status = "homing " + why;
        }
    }

    /** True when the motor has been pushed harder than minPower for this long without the turret moving half a degree. */
    private boolean stuck(double power, double minPower, double seconds) {
        if (Math.abs(angle - movedFrom) > 0.5 || Math.abs(power) <= minPower) {
            movedFrom = angle;
            sinceMoved.reset();
        }
        return sinceMoved.seconds() > seconds;
    }

    private static double powerToward(double errorDeg) {
        if (Math.abs(errorDeg) < CLOSE_ENOUGH_DEG) return 0;
        double p = Math.min(MAX_POWER, Math.max(MIN_POWER, Math.abs(errorDeg) * KP));
        return Math.signum(errorDeg) * p;
    }

    /** Turns to the goal's angle and keeps up with it while the robot drives and turns. */
    private double followPower(Aim goal) {
        double want = Math.max(-SOFT_LIMIT_DEG, Math.min(SOFT_LIMIT_DEG, goal.turretDeg)), off = want - angle;
        onTarget = Math.abs(off) < ON_TARGET_DEG && want == goal.turretDeg;
        status = onTarget ? "aim: ON TARGET" : String.format("aim: %.1f deg off", off);
        double p = goal.turretRate / DEG_PER_SEC + off * TRACK_KP;
        if (Math.abs(off) > 0.7 && Math.abs(p) < MIN_POWER) p = Math.signum(off) * MIN_POWER;
        return Math.max(-MAX_POWER, Math.min(MAX_POWER, p));
    }

    /** Hands a new camera picture to the goal finder. Call once per loop, before update(). */
    public void look(Aim goal, boolean red) {
        if (motor == null || limelight == null) return;
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > 150 || r.getControlHubTimeStamp() == lastPicture) return;
        lastPicture = r.getControlHubTimeStamp();
        double[] x = new double[4], y = new double[4];
        int[] n = new int[4];
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int g = group(f.getFiducialId(), red);
            if (g < 0) continue;
            x[g] += f.getTargetXDegrees();
            y[g] += f.getTargetYDegrees();
            n[g]++;
        }
        int best = -1;                                       // the raised CELL is the group highest in the picture
        for (int g = 0; g < 4; g++) if (n[g] > 0 && (best < 0 || y[g] / n[g] > y[best] / n[best])) best = g;
        if (best >= 0) goal.seen(x[best] / n[best], y[best] / n[best], n[best],
                (r.getStaleness() + r.getCaptureLatency() + r.getTargetingLatency()) / 1000.0);
    }

    // BIOBUZZ tags: red 30-33 (scoring side) and 34-37 (audience side), blue 38-41 (audience) and 42-45 (scoring).
    // Each group of four sits on one CELL. Returns the group, or -1 when it isn't this alliance's tag.
    private static int group(int id, boolean red) {
        int g = Math.floorDiv(id - 30, 4);
        return g < 0 || g > 3 || (g < 2) != red ? -1 : g;
    }

    private double aimPower(boolean red, boolean search) {
        Double right = tagsDegreesRight(red);
        if (right == null && search && limelight != null) {
            if (Math.abs(angle) > SOFT_LIMIT_DEG - 12) searchWay = angle > 0 ? -1 : 1;
            status = "aim: looking for the " + (red ? "RED" : "BLUE") + " tags";
            return searchWay * SEARCH_POWER;
        }
        if (right == null) { status = "aim: no " + (red ? "RED" : "BLUE") + " tags seen"; return 0; }
        double p = powerToward(-right);                      // tags to the right = turn right
        status = p == 0 ? "aim: ON TARGET" : String.format("aim: %.1f deg off", right);
        return p;
    }

    /** How far right of the camera's middle this alliance's tags are, or null if none are seen. */
    private Double tagsDegreesRight(boolean red) {
        if (limelight == null) return null;
        LLResult r = limelight.getLatestResult();
        if (r == null || !r.isValid() || r.getStaleness() > 150) return null;
        // Aim at the middle of the group closest to straight ahead.
        double[] sum = new double[4];
        int[] n = new int[4];
        for (LLResultTypes.FiducialResult f : r.getFiducialResults()) {
            int g = group(f.getFiducialId(), red);
            if (g < 0) continue;
            sum[g] += f.getTargetXDegrees();
            n[g]++;
        }
        Double best = null;
        for (int g = 0; g < 4; g++) {
            if (n[g] > 0 && (best == null || Math.abs(sum[g] / n[g]) < Math.abs(best))) best = sum[g] / n[g];
        }
        return best;
    }

    public void stop() {
        if (motor != null) motor.setPower(0);
        if (limelight != null) limelight.stop();
    }
}
