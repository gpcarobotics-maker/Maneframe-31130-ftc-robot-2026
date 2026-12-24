package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * BIOBUZZ TELEOP (see setup/WIRING.txt for where everything plugs in).
 *
 * Ball path: intake band drum -> lane feeder -> fixed lift -> turret lift -> flywheel (two 90 mm grip wheels, fixed hood).
 *
 * Runs on the present robot AND on the new one (CAD AV2.2). ON THE PRESENT ROBOT SET FAST_FLYWHEEL = false (TUNE section):
 * its flywheel pulleys are equal, so with "true" it shoots far too slowly. The turret motor, its home switch, the lane feeder and the
 * two color sensors are used when the Robot Configuration has them, and skipped when it doesn't. The screen lists what's missing.
 *
 * CONTROLLER 1 (driver)
 *   Left stick ........ drive and strafe          Right stick X .. turn
 *   R1 (hold) ......... slow mode (40%)
 *   Share ............. field-centric on/off      Options ........ "forward" is where the robot points now
 *
 * CONTROLLER 2 (operator)
 *   L2 (hold) ......... intake: band drum + lane feeder + fixed lift, and the turret lift until a ball is waiting
 *   Cross (hold) ...... stage: turret lift slowly brings a ball up toward the flywheel
 *   L1 (hold) ......... unjam: everything runs backward
 *   R1 (hold) ......... spin the flywheel up without shooting
 *   R2 (hold) ......... SHOOT: spins up, then feeds once the flywheel is at speed
 *   R2 + Cross ........ feed NOW, without waiting for the speed
 *   Square / Circle ... flywheel speed for POLLEN / NECTAR (the hand-off sensor picks it when it sees a ball)
 *   Share ............. ball sensor on/off (turn it off if it misreads: then stage with Cross)
 *   D-pad up / down ... flywheel speed +/- 100 rpm for both balls
 *   Right stick X ..... turn the turret (stops at +/-165 degrees)
 *   Triangle .......... turret back to the front
 *   D-pad right ....... AUTO-AIM on: the turret follows our goal and the flywheel speed follows the distance, also while
 *                       driving. R2 then shoots only when everything lines up (R2 + Cross = feed anyway)
 *   D-pad left ........ auto-aim off (so does the right stick)
 *   Options ........... home the turret on its switch
 *   Controller 2 rumbles when the flywheel is at speed (auto-aim: when it can shoot).
 *
 * DURING INIT (controller 2): D-pad left / right = BLUE / RED alliance. Triangle = the turret points straight forward now.
 * START: point the turret straight forward before the FIRST INIT after power-on, or home it with Options.
 *
 * Change the numbers in the TUNE section (turret: Turret.java) and rebuild to adjust.
 */
@TeleOp(name = "BioBuzz TeleOp", group = "Drive")
public class BioBuzzTeleOp extends LinearOpMode {

    // ================= TUNE =================
    // Drive
    public static double SLOW_MODE = 0.4;
    public static DcMotorSimple.Direction FRONT_LEFT_DIR = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction FRONT_RIGHT_DIR = DcMotorSimple.Direction.FORWARD;
    public static DcMotorSimple.Direction BACK_LEFT_DIR = DcMotorSimple.Direction.REVERSE;
    public static DcMotorSimple.Direction BACK_RIGHT_DIR = DcMotorSimple.Direction.REVERSE;

    // Intake band drum (two continuous servos, mirrored) and lane feeder (one continuous servo)
    public static double INTAKE_POWER = 1.0;
    public static boolean INTAKE_LEFT_REVERSED = true;
    public static boolean INTAKE_RIGHT_REVERSED = false;
    public static double FEEDER_POWER = 1.0;
    public static boolean FEEDER_REVERSED = false;        // NOT CHECKED YET: it must push balls back into the fixed lift

    // Lifts (HD Hex motors, power 0 to 1)
    public static double FIXED_LIFT_POWER = 1.0;
    public static double TURRET_LIFT_STAGE_POWER = 0.5;   // bringing a ball up to the waiting spot
    public static double TURRET_LIFT_FEED_POWER = 1.0;    // pushing the waiting ball into the flywheel
    public static boolean FIXED_LIFT_REVERSED = true;     // confirmed on the present robot 2026-12-19; check again on the new one
    public static boolean TURRET_LIFT_REVERSED = true;    // confirmed on the present robot 2026-12-19; check again on the new one

    // Ball sensors (mm). In the CAD a waiting NECTAR is 4.6 mm from the hand-off sensor and a POLLEN 15.5 mm.
    // The sensor never reads under about 6 mm. Set these from the numbers on the screen with real balls.
    public static double BALL_WAITING_MM = 25;   // hand-off: closer than this = a ball is waiting
    public static double NECTAR_MM = 10;         // hand-off: closer than this = NECTAR (big ball), else POLLEN
    public static double LANE_BALL_MM = 35;      // lane: closer than this = a ball is in the lane (NECTAR 13.9, POLLEN 22.8)

    // Flywheel (rpm at the grip wheels). CAD AV2.2: HD Hex + 3:1 UltraPlanetary, then a 45T pulley driving a 15T one.
    // true = 45T/15T pulleys (new robot). false = equal pulleys (the robot before AV2.2).
    // MUST match the robot: "false" with the new pulleys would spin the wheels 3 times too fast.
    public static boolean FAST_FLYWHEEL = true;
    // From the CAD's simulation, NOT tested. Distance = turret's middle to the middle of the CELL's opening:
    //   POLLEN  1.0 m 2560   1.5 m 2580   2.0 m 2780   2.5 m 3100   3.0 m 3350
    //   NECTAR  1.0 to 1.5 m 3750   1.75 m 3850   (farther: don't count on it)
    public static double POLLEN_RPM = 2700;
    public static double NECTAR_RPM = 3800;
    public static double OLD_POLLEN_RPM = 1750;  // used when FAST_FLYWHEEL is false
    public static double OLD_NECTAR_RPM = 1850;
    public static double RPM_STEP = 100;         // one press of D-pad up / down
    public static double MAX_RPM = 4000;         // never ask for more (it can overshoot about 6%): REV gives no top speed for the grip wheels
    public static double MOTOR_TOP_RPM = 5000;   // for the speed control: between the 4200 measured 2026-11-13 (TEAM_LOG) and the 6000 on the box
    public static double RPM_READY_BAND = 60;    // at speed when within this many rpm
    public static double READY_SEC = 0.15;       // ... and has stayed there this long
    public static double RPM_BOOST_BELOW = 300;  // full power again after dropping this far below the target
    public static double TOPPED_OUT_SEC = 1.0;   // no faster for this long at full power = this is all it has: allow the shot
    public static double TOPPED_OUT_MIN = 0.7;   // ... but only above this part of the target
    public static boolean FLYWHEEL_REVERSED = false;

    // ================= FIXED NUMBERS (from the parts) =================
    private static final double HD_HEX_TICKS_PER_REV = 28;           // encoder on the motor, before the gearbox
    private static final double ULTRA_3 = 84.0 / 29.0;                // "3:1" cartridge, really 2.89:1
    private static final double FLYWHEEL_PULLEYS = 45.0 / 15.0;       // motor pulley / flywheel pulley

    // ================= HARDWARE =================
    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx flywheel, turretLift, fixedLift;
    private CRServo intakeLeft, intakeRight;
    private CRServo laneFeeder;                     // null if not in the Robot Configuration
    private DistanceSensor handoff, lane;           // null if not in the Robot Configuration
    private Turret turret;
    private Pods pods;
    private final Aim aim = new Aim();

    // State
    private static boolean redAlliance = false;     // kept when the OpMode is restarted
    private boolean fieldCentric = false;
    private boolean autoAim = false;
    private double rpmTrim = 0;
    private double rpm = 0;                         // flywheel, read once per loop
    private boolean wasAtSpeed = false;
    private boolean boosting = true;                // flywheel at full power, on its way up
    private double plateauRpm = 0;                  // for spotting that the flywheel can't go faster
    private final ElapsedTime plateauTimer = new ElapsedTime();
    private final ElapsedTime readyTimer = new ElapsedTime();   // time spent inside the ready band
    private boolean nectarMode = false;             // flywheel speed: false = POLLEN, true = NECTAR
    private boolean useBallSensor = true;
    private double handoffMm = 999, laneMm = 999;
    private double closestMm = 999;                 // closest reading since this ball arrived
    private boolean laneHadBall = false;
    private String missing = "";

    @Override
    public void runOpMode() {
        initHardware();

        while (opModeInInit()) {
            if (gamepad2.dpadLeftWasPressed()) redAlliance = false;
            if (gamepad2.dpadRightWasPressed()) redAlliance = true;
            if (gamepad2.triangleWasPressed()) turret.setFrontHere();
            telemetry.addLine("BioBuzz TeleOp ready. Press PLAY.");
            telemetry.addData("Alliance", (redAlliance ? "RED" : "BLUE") + "  (controller 2 D-pad left = BLUE, right = RED)");
            if (turret.fitted()) telemetry.addData("Turret", "%.0f deg. If it points straight forward and this isn't 0, press Triangle", turret.degrees());
            telemetry.addData("Flywheel pulleys", FAST_FLYWHEEL ? "45T / 15T (FAST_FLYWHEEL = true)" : "EQUAL (FAST_FLYWHEEL = false). WRONG for the new robot!");
            if (!missing.isEmpty()) telemetry.addData("Not in the configuration", missing);
            telemetry.update();
        }
        if (isStopRequested()) { turret.stop(); return; }

        while (opModeIsActive()) {
            pods.update();
            readBallSensors();
            drive();
            aimAtGoal();
            ballPath();
            show();
        }
        stopAll();
    }

    // ---------------------------------------------------------------- setup
    private void initHardware() {
        // Read each hub's motors, encoders and switches in one go: faster loops.
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);

        frontLeft  = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft   = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight  = hardwareMap.get(DcMotorEx.class, "backRight");
        frontLeft.setDirection(FRONT_LEFT_DIR);
        backLeft.setDirection(BACK_LEFT_DIR);
        frontRight.setDirection(FRONT_RIGHT_DIR);
        backRight.setDirection(BACK_RIGHT_DIR);
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, backLeft, frontRight, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        pods = new Pods(hardwareMap, frontLeft, backLeft, frontRight, backRight);

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(FLYWHEEL_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // coast down, don't brake the wheels
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double f = 32767.0 / (MOTOR_TOP_RPM / 60.0 * HD_HEX_TICKS_PER_REV);
        flywheel.setVelocityPIDFCoefficients(0.5 * f, 0.05 * f, 0, f);

        turretLift = hardwareMap.get(DcMotorEx.class, "turretLift");
        turretLift.setDirection(TURRET_LIFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turretLift.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);  // holds the waiting ball
        turretLift.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        fixedLift = hardwareMap.get(DcMotorEx.class, "fixedLift");
        fixedLift.setDirection(FIXED_LIFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        fixedLift.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fixedLift.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        intakeLeft  = hardwareMap.get(CRServo.class, "intakeLeft");
        intakeRight = hardwareMap.get(CRServo.class, "intakeRight");
        intakeLeft.setDirection(INTAKE_LEFT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        intakeRight.setDirection(INTAKE_RIGHT_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);

        // New robot only: each of these is null when the Robot Configuration doesn't have it.
        turret = new Turret(hardwareMap);
        turret.startCamera();
        laneFeeder = hardwareMap.tryGet(CRServo.class, "laneFeeder");
        if (laneFeeder != null) laneFeeder.setDirection(FEEDER_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        handoff = hardwareMap.tryGet(DistanceSensor.class, "handoffColor");
        lane = hardwareMap.tryGet(DistanceSensor.class, "laneColor");

        missing = (turret.fitted() ? "" : "turret ") + (turret.hasHomeSwitch() ? "" : "turretHome ")
                + (laneFeeder != null ? "" : "laneFeeder ") + (handoff != null ? "" : "handoffColor ")
                + (lane != null ? "" : "laneColor ") + (pods.hasImu() ? "" : "imu ");
    }

    // ---------------------------------------------------------------- turret and auto-aim (controller 2)
    private void aimAtGoal() {
        boolean front = gamepad2.triangleWasPressed(), home = gamepad2.optionsWasPressed();
        if (gamepad2.dpadRightWasPressed()) autoAim = turret.fitted();
        if (gamepad2.dpadLeftWasPressed() || front || home || Math.abs(gamepad2.right_stick_x) > 0.1) autoAim = false;

        if (pods.hasImu()) {                      // without a heading the goal's place can't be remembered
            aim.remember(pods, turret.readDegrees());
            turret.look(aim, redAlliance);
            aim.update(pods, nectarMode);
        }
        turret.update(gamepad2.right_stick_x, front, home, autoAim, redAlliance, aim);
    }

    /** Auto-aim also sets the flywheel speed and decides when to feed. Not on the old pulleys: the table is for the new ones. */
    private boolean autoShot() { return autoAim && FAST_FLYWHEEL && pods.hasImu(); }

    // ---------------------------------------------------------------- drive (controller 1)
    private void drive() {
        double y  = -gamepad1.left_stick_y;   // forward
        double x  =  gamepad1.left_stick_x;   // right
        double rx =  gamepad1.right_stick_x;  // turn right

        if (gamepad1.shareWasPressed() && pods.hasImu()) fieldCentric = !fieldCentric;
        if (gamepad1.optionsWasPressed()) { pods.reset(); aim.clear(); }
        if (fieldCentric) {
            double h = pods.heading;          // left is +
            double fx = x * Math.cos(h) + y * Math.sin(h);
            y = y * Math.cos(h) - x * Math.sin(h);
            x = fx;
        }

        double scale = gamepad1.right_bumper ? SLOW_MODE : 1.0;
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower(scale * (y + x + rx) / d);
        backLeft.setPower(scale * (y - x + rx) / d);
        frontRight.setPower(scale * (y - x - rx) / d);
        backRight.setPower(scale * (y + x - rx) / d);
    }

    // ---------------------------------------------------------------- ball sensors
    static double readMm(DistanceSensor sensor) {
        if (sensor == null) return 999;
        double mm = sensor.getDistance(DistanceUnit.MM);
        return Double.isNaN(mm) ? 999 : mm;
    }

    private boolean ballSensorOn() { return handoff != null && useBallSensor; }

    private boolean ballWaiting() { return ballSensorOn() && handoffMm < BALL_WAITING_MM; }

    private void readBallSensors() {
        if (gamepad2.shareWasPressed()) useBallSensor = !useBallSensor;
        if (ballSensorOn()) handoffMm = readMm(handoff);
        if (ballWaiting()) {
            // A ball is round, so its edge reads farther away than its middle: go by the closest reading.
            closestMm = Math.min(closestMm, handoffMm);
            nectarMode = closestMm < NECTAR_MM;
        } else {
            closestMm = 999;
        }

        laneMm = readMm(lane);
        boolean laneHasBall = laneMm < LANE_BALL_MM;
        if (laneHasBall && !laneHadBall) gamepad1.rumble(100);   // tell the driver a ball is in
        laneHadBall = laneHasBall;
    }

    // ---------------------------------------------------------------- intake, lifts, flywheel (controller 2)
    private double targetRpm() {
        double base = autoShot() && aim.possible ? aim.rpm : FAST_FLYWHEEL ? (nectarMode ? NECTAR_RPM : POLLEN_RPM) : (nectarMode ? OLD_NECTAR_RPM : OLD_POLLEN_RPM);
        return Math.max(0, Math.min(base + rpmTrim, MAX_RPM));
    }

    /** Motor encoder ticks for one turn of the flywheel. */
    static double ticksPerRev() {
        return HD_HEX_TICKS_PER_REV * ULTRA_3 / (FAST_FLYWHEEL ? FLYWHEEL_PULLEYS : 1.0);
    }

    /** True when the flywheel has run at full power for a while without getting any faster. */
    private boolean toppedOut(double target) {
        if (rpm > plateauRpm + 40 || rpm < plateauRpm - 100) {   // still speeding up, or a ball just slowed it
            plateauRpm = rpm;
            plateauTimer.reset();
        }
        return rpm > TOPPED_OUT_MIN * target && plateauTimer.seconds() > TOPPED_OUT_SEC;
    }

    private void ballPath() {
        if (gamepad2.dpadUpWasPressed()) rpmTrim += RPM_STEP;
        if (gamepad2.dpadDownWasPressed()) rpmTrim -= RPM_STEP;
        if (gamepad2.squareWasPressed()) nectarMode = false;
        if (gamepad2.circleWasPressed()) nectarMode = true;
        boolean stage = gamepad2.cross;

        boolean shoot = gamepad2.right_trigger > 0.5;
        boolean spin = shoot || gamepad2.right_bumper;
        boolean intake = gamepad2.left_trigger > 0.5;
        boolean unjam = gamepad2.left_bumper;

        // Flywheel: full power up to the target, then the hub's velocity PIDF holds it. Back to full power only after a
        // big drop, so the PIDF gets time to settle on the target instead of hanging just below it.
        double target = targetRpm();
        rpm = flywheel.getVelocity() / ticksPerRev() * 60.0;
        if (Math.abs(target - rpm) > RPM_READY_BAND) readyTimer.reset();
        boolean steady = readyTimer.seconds() >= READY_SEC;
        boolean lined = !autoShot() || (aim.clearToShoot() && turret.onTarget());
        boolean atSpeed = false;
        if (spin) {
            if (rpm >= target) boosting = false;
            else if (rpm < target - RPM_BOOST_BELOW) boosting = true;
            if (boosting) {
                flywheel.setPower(1.0);
                atSpeed = steady || toppedOut(target);     // a tired battery must not block every shot
            } else {
                flywheel.setVelocity(target / 60.0 * ticksPerRev());
                atSpeed = steady || (rpm < target && toppedOut(target));
            }
        } else {
            flywheel.setPower(0);
            boosting = true;
            plateauRpm = 0;
            plateauTimer.reset();
        }
        if (autoShot()) atSpeed = steady && lined;         // no "as fast as it goes" shots here: they would fall short
        if (atSpeed && !wasAtSpeed) gamepad2.rumble(200);
        wasAtSpeed = atSpeed;

        double drum = 0, feeder = 0, fixed = 0, lift = 0;
        if (unjam) {
            drum = -INTAKE_POWER; feeder = -FEEDER_POWER; fixed = -FIXED_LIFT_POWER; lift = -TURRET_LIFT_STAGE_POWER;
        } else {
            if (intake) { drum = INTAKE_POWER; feeder = FEEDER_POWER; fixed = FIXED_LIFT_POWER; }
            boolean bringOneUp = ballSensorOn() && !ballWaiting();
            if (shoot) {
                feeder = FEEDER_POWER;                            // keep the next ball coming
                fixed = FIXED_LIFT_POWER;
                lift = atSpeed || stage ? TURRET_LIFT_FEED_POWER  // fire only at speed, or when Cross says so
                        : bringOneUp ? TURRET_LIFT_STAGE_POWER : 0;
            } else if (stage || (intake && bringOneUp)) {
                lift = TURRET_LIFT_STAGE_POWER;                   // bring a ball up to the waiting spot
            }
        }
        intakeLeft.setPower(drum);
        intakeRight.setPower(drum);
        if (laneFeeder != null) laneFeeder.setPower(feeder);
        fixedLift.setPower(fixed);
        turretLift.setPower(lift);
    }

    // ---------------------------------------------------------------- screen (Driver Hub)
    private void show() {
        telemetry.addData("Drive", "%s  heading %.0f", fieldCentric ? "FIELD-centric" : "robot-centric", Math.toDegrees(pods.heading));
        if (turret.fitted()) telemetry.addData("Turret", "%.0f deg  %s", turret.degrees(), turret.status());
        if (autoAim) {
            telemetry.addData("AUTO-AIM", !pods.hasImu() ? "turret only: no imu" : !FAST_FLYWHEEL ? "turret only: old pulleys"
                    : !aim.clearToShoot() ? aim.why : !turret.onTarget() ? "turning" : wasAtSpeed ? "SHOOT" : "flywheel");
            if (aim.possible) telemetry.addData("Goal", "%.2f m away. Goal at %s", aim.distance / 1000, aim.goalAt());
        } else if (turret.fitted()) telemetry.addData("AUTO-AIM", "off (D-pad right = on)");
        telemetry.addData("Ball type", nectarMode ? "NECTAR (Square = POLLEN)" : "POLLEN (Circle = NECTAR)");
        if (handoff != null) {
            telemetry.addData("Ball waiting", useBallSensor
                    ? (ballWaiting() ? "YES" : "no") + String.format(" (%.0f mm)", handoffMm)
                    : "sensor OFF (Share), stage with Cross");
        }
        if (lane != null) telemetry.addData("Lane", (laneHadBall ? "BALL" : "empty") + String.format(" (%.0f mm)", laneMm));
        telemetry.addData("Flywheel", "%.0f / %.0f rpm (trim %+.0f)%s", rpm, targetRpm(), rpmTrim,
                wasAtSpeed ? (rpm < targetRpm() - RPM_READY_BAND ? "  as fast as it goes" : "  AT SPEED") : "");
        if (!missing.isEmpty()) telemetry.addData("Not in the configuration", missing);
        telemetry.update();
    }

    private void stopAll() {
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, backLeft, frontRight, backRight, flywheel, turretLift, fixedLift}) {
            m.setPower(0);
        }
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
        if (laneFeeder != null) laneFeeder.setPower(0);
        turret.stop();
    }
}
