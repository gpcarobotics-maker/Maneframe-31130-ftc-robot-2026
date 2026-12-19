package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * BIOBUZZ TELEOP for the new turret robot (see setup/WIRING.txt for where everything plugs in).
 *
 * Ball path: intake band drum -> fixed lift -> turret lift -> flywheel (two 90 mm grip wheels, fixed hood).
 * The hand-off color sensor at the top of the turret lift sees the waiting ball: a NECTAR sits about
 * 3 mm away, a POLLEN about 14 mm, so the flywheel speed is picked for that ball.
 *
 * CONTROLLER 1 (driver)
 *   Left stick ........ drive and strafe          Right stick X .. turn
 *   R1 (hold) ......... slow mode (40%)
 *   Share ............. field-centric on/off (needs the Pinpoint)
 *   Options ........... reset field-centric heading (point the robot away from you first)
 *
 * CONTROLLER 2 (operator)
 *   L2 (hold) ......... intake: band drum + fixed lift, and the turret lift until a ball is waiting
 *   L1 (hold) ......... unjam: everything runs backward
 *   R1 (hold) ......... spin the flywheel up without shooting
 *   R2 (hold) ......... SHOOT: spins up, then feeds the waiting ball once the flywheel is at speed
 *   Right stick X ..... turn the turret (stops at +/-165 degrees)
 *   Triangle .......... turret back to the front (0 degrees)
 *   Options ........... home the turret on its touch sensor
 *   D-pad up / down ... flywheel speed +/- 50 rpm for both balls
 *   Controller 2 rumbles when the flywheel is at speed.
 *
 * START: put the turret facing straight forward (0 degrees) before INIT, or press Options to home it.
 * Every number in the TUNE section can be changed live in Panels (http://192.168.43.1:8001).
 */
@Configurable
@TeleOp(name = "BioBuzz TeleOp", group = "Drive")
public class BioBuzzTeleOp extends LinearOpMode {

    // ================= TUNE (also live in Panels) =================
    // Drive
    public static double SLOW_MODE = 0.4;

    // Intake band drum (two continuous servos, mirrored)
    public static double INTAKE_POWER = 1.0;
    public static boolean INTAKE_LEFT_REVERSED = true;
    public static boolean INTAKE_RIGHT_REVERSED = false;

    // Lifts (HD Hex motors, power 0 to 1)
    public static double FIXED_LIFT_POWER = 1.0;
    public static double TURRET_LIFT_STAGE_POWER = 0.5;   // bringing a ball up to the waiting spot
    public static double TURRET_LIFT_FEED_POWER = 1.0;    // pushing the waiting ball into the flywheel
    public static boolean FIXED_LIFT_REVERSED = false;
    public static boolean TURRET_LIFT_REVERSED = false;

    // Hand-off sensor (mm from the sensor)
    public static double BALL_WAITING_MM = 20;   // closer than this = a ball is waiting
    public static double NECTAR_MM = 8;          // closer than this = NECTAR (big ball), else POLLEN

    // Flywheel (rpm at the grip wheels; HD Hex + 3:1 UltraPlanetary, belted 1:1, about 2070 rpm free)
    public static double POLLEN_RPM = 1750;
    public static double NECTAR_RPM = 1850;
    public static double RPM_READY_BAND = 60;    // at speed when within this many rpm
    public static double RPM_BOOST_BELOW = 150;  // full power until this close, then the hub's PIDF
    public static boolean FLYWHEEL_REVERSED = false;

    // Turret (HD Hex + 3:1 + 4:1 UltraPlanetary, 20T pinion on the 200T turntable gear)
    public static double TURRET_MAX_POWER = 0.6;
    public static double TURRET_SOFT_LIMIT_DEG = 165;
    public static double TURRET_SLOW_ZONE_DEG = 20;   // slows down this close to a limit
    public static double TURRET_HOLD_KP = 0.02;       // power per degree when moving to a target
    public static double TURRET_HOME_DEG = -170;      // turret angle when the touch sensor is pressed
    public static double TURRET_HOME_POWER = 0.25;
    public static boolean TURRET_REVERSED = false;    // + power must turn the turret counter-clockwise (seen from above)

    // ================= FIXED NUMBERS (from the parts) =================
    private static final double HD_HEX_TICKS_PER_REV = 28;           // encoder on the motor, before the gearbox
    private static final double ULTRA_3 = 84.0 / 29.0;                // "3:1" cartridge, really 2.89:1
    private static final double ULTRA_4 = 76.0 / 21.0;                // "4:1" cartridge, really 3.62:1
    private static final double FLYWHEEL_TICKS_PER_REV = HD_HEX_TICKS_PER_REV * ULTRA_3;
    private static final double TURRET_TICKS_PER_DEG = HD_HEX_TICKS_PER_REV * ULTRA_3 * ULTRA_4 * (200.0 / 20.0) / 360.0;
    private static final double FLYWHEEL_FREE_TICKS_PER_SEC = 6000.0 / 60.0 * HD_HEX_TICKS_PER_REV;

    // ================= HARDWARE =================
    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx flywheel, turret, turretLift, fixedLift;
    private CRServo intakeLeft, intakeRight;
    private DistanceSensor handoff;
    private TouchSensor turretHome;
    private Localizer pinpoint;   // null if the Pinpoint isn't working

    private TelemetryManager panels;

    // State
    private boolean fieldCentric = false;
    private double turretOffsetDeg = 0;        // angle the encoder's 0 stands for
    private boolean turretHomed = false;
    private boolean homing = false;
    private final ElapsedTime homingTimer = new ElapsedTime();
    private boolean turretToFront = false;
    private double rpmTrim = 0;
    private boolean wasAtSpeed = false;

    @Override
    public void runOpMode() {
        panels = PanelsTelemetry.INSTANCE.getTelemetry();
        initHardware();

        panels.addLine("BioBuzz TeleOp ready.");
        panels.addLine("Turret must face straight forward now (or press Options on controller 2 after PLAY to home it).");
        panels.addData("Pinpoint", pinpoint != null ? "OK (field-centric available)" : "not found (robot-centric only)");
        panels.update(telemetry);

        waitForStart();

        while (opModeIsActive()) {
            if (pinpoint != null) pinpoint.update();
            drive();
            turret();
            ballPath();
            show();
        }
        stopAll();
    }

    // ---------------------------------------------------------------- setup
    private void initHardware() {
        frontLeft  = hardwareMap.get(DcMotorEx.class, "frontLeft");
        backLeft   = hardwareMap.get(DcMotorEx.class, "backLeft");
        frontRight = hardwareMap.get(DcMotorEx.class, "frontRight");
        backRight  = hardwareMap.get(DcMotorEx.class, "backRight");
        // One place for the drive directions: pedro/Constants.java (the Mecanum Tuner checks them).
        frontLeft.setDirection(Constants.drivetrainConfig.frontLeftDirection.get());
        backLeft.setDirection(Constants.drivetrainConfig.backLeftDirection.get());
        frontRight.setDirection(Constants.drivetrainConfig.frontRightDirection.get());
        backRight.setDirection(Constants.drivetrainConfig.backRightDirection.get());
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, backLeft, frontRight, backRight}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        flywheel = hardwareMap.get(DcMotorEx.class, "flywheel");
        flywheel.setDirection(FLYWHEEL_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);  // coast down, don't brake the wheels
        flywheel.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        double f = 32767.0 / FLYWHEEL_FREE_TICKS_PER_SEC;
        flywheel.setVelocityPIDFCoefficients(0.5 * f, 0.05 * f, 0, f);

        turret = hardwareMap.get(DcMotorEx.class, "turret");
        turret.setDirection(TURRET_REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);  // facing forward at INIT = 0 degrees
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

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

        handoff = hardwareMap.get(DistanceSensor.class, "handoffColor");
        turretHome = hardwareMap.get(TouchSensor.class, "turretHome");

        try {
            pinpoint = Constants.localizer(hardwareMap);
            pinpoint.setPose(new Pose(0, 0, 0));
        } catch (Exception e) {
            pinpoint = null;
        }
    }

    // ---------------------------------------------------------------- drive (controller 1)
    private void drive() {
        double y  = -gamepad1.left_stick_y;   // forward
        double x  =  gamepad1.left_stick_x;   // right
        double rx =  gamepad1.right_stick_x;  // turn right

        if (gamepad1.shareWasPressed() && pinpoint != null) fieldCentric = !fieldCentric;
        if (gamepad1.optionsWasPressed() && pinpoint != null) pinpoint.setPose(new Pose(0, 0, 0));

        if (fieldCentric && pinpoint != null) {
            double h = pinpoint.pose().heading();   // counter-clockwise positive
            double rotX = x * Math.cos(-h) - y * Math.sin(-h);
            double rotY = x * Math.sin(-h) + y * Math.cos(-h);
            x = rotX * 1.1;  // strafing is a little slower than driving
            y = rotY;
        }

        double scale = gamepad1.right_bumper ? SLOW_MODE : 1.0;
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower(scale * (y + x + rx) / d);
        backLeft.setPower(scale * (y - x + rx) / d);
        frontRight.setPower(scale * (y - x - rx) / d);
        backRight.setPower(scale * (y + x - rx) / d);
    }

    // ---------------------------------------------------------------- turret (controller 2)
    private double turretDeg() {
        return turret.getCurrentPosition() / TURRET_TICKS_PER_DEG + turretOffsetDeg;
    }

    private void turret() {
        if (gamepad2.optionsWasPressed()) { homing = true; homingTimer.reset(); turretToFront = false; }
        if (gamepad2.triangleWasPressed()) turretToFront = true;

        // Homing: turn slowly toward the negative stop until the touch sensor is pressed.
        if (homing) {
            if (turretHome.isPressed()) {
                turret.setPower(0);
                turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                turretOffsetDeg = TURRET_HOME_DEG;
                turretHomed = true;
                homing = false;
                turretToFront = true;   // then go back to the front
            } else if (homingTimer.seconds() > 8 || Math.abs(gamepad2.right_stick_x) > 0.2) {
                homing = false;          // gave up, or the operator took over
                turret.setPower(0);
            } else {
                turret.setPower(-TURRET_HOME_POWER);
            }
            return;
        }

        double angle = turretDeg();
        double stick = gamepad2.right_stick_x;
        double power;
        if (Math.abs(stick) > 0.05) {
            turretToFront = false;
            power = -stick * TURRET_MAX_POWER;   // stick right = turret turns clockwise (to the right)
        } else if (turretToFront) {
            double error = 0 - angle;
            power = clamp(error * TURRET_HOLD_KP, -TURRET_MAX_POWER, TURRET_MAX_POWER);
            if (Math.abs(error) < 2) { power = 0; turretToFront = false; }
        } else {
            power = 0;
        }

        // Soft limits: slow down near +/-165 degrees and never push past them.
        double room = power > 0 ? TURRET_SOFT_LIMIT_DEG - angle : angle + TURRET_SOFT_LIMIT_DEG;
        if (power != 0 && room < TURRET_SLOW_ZONE_DEG) power *= Math.max(0, room / TURRET_SLOW_ZONE_DEG);
        turret.setPower(power);
    }

    // ---------------------------------------------------------------- intake, lifts, flywheel (controller 2)
    private boolean ballWaiting() {
        return handoffMm() < BALL_WAITING_MM;
    }

    private double handoffMm() {
        double mm = handoff.getDistance(DistanceUnit.MM);
        return Double.isNaN(mm) ? 999 : mm;
    }

    private double targetRpm() {
        boolean nectar = ballWaiting() && handoffMm() < NECTAR_MM;
        return (nectar ? NECTAR_RPM : POLLEN_RPM) + rpmTrim;
    }

    private double flywheelRpm() {
        return flywheel.getVelocity() / FLYWHEEL_TICKS_PER_REV * 60.0;
    }

    private void ballPath() {
        if (gamepad2.dpadUpWasPressed()) rpmTrim += 50;
        if (gamepad2.dpadDownWasPressed()) rpmTrim -= 50;

        boolean shoot = gamepad2.right_trigger > 0.5;
        boolean spin = shoot || gamepad2.right_bumper;
        boolean intake = gamepad2.left_trigger > 0.5;
        boolean unjam = gamepad2.left_bumper;

        // Flywheel: full power until close, then the hub's velocity PIDF holds the speed.
        double target = targetRpm();
        boolean atSpeed = false;
        if (spin) {
            double rpm = flywheelRpm();
            if (rpm < target - RPM_BOOST_BELOW) {
                flywheel.setPower(1.0);
            } else {
                flywheel.setVelocity(target / 60.0 * FLYWHEEL_TICKS_PER_REV);
            }
            atSpeed = Math.abs(target - rpm) < RPM_READY_BAND;
        } else {
            flywheel.setPower(0);
        }
        if (atSpeed && !wasAtSpeed) gamepad2.rumble(200);
        wasAtSpeed = atSpeed;

        double drum = 0, fixed = 0, lift = 0;
        if (unjam) {
            drum = -INTAKE_POWER; fixed = -FIXED_LIFT_POWER; lift = -TURRET_LIFT_STAGE_POWER;
        } else {
            if (intake) { drum = INTAKE_POWER; fixed = FIXED_LIFT_POWER; }
            if (shoot) {
                fixed = FIXED_LIFT_POWER;                         // keep the next ball coming
                lift = atSpeed ? TURRET_LIFT_FEED_POWER : 0;      // fire only at speed
            } else if (intake && !ballWaiting()) {
                lift = TURRET_LIFT_STAGE_POWER;                   // bring a ball up to the waiting spot
            }
        }
        intakeLeft.setPower(drum);
        intakeRight.setPower(drum);
        fixedLift.setPower(fixed);
        turretLift.setPower(lift);
    }

    // ---------------------------------------------------------------- screen (Driver Hub + Panels)
    private void show() {
        panels.addData("Drive", fieldCentric ? "FIELD-centric" : "robot-centric");
        panels.addData("Turret", String.format("%.0f deg%s", turretDeg(),
                homing ? "  (homing...)" : turretHomed ? "  (homed)" : "  (zero = facing forward at INIT)"));
        panels.addData("Ball waiting", ballWaiting()
                ? (handoffMm() < NECTAR_MM ? "NECTAR" : "POLLEN") + String.format(" (%.0f mm)", handoffMm())
                : "no");
        panels.addData("Flywheel", String.format("%.0f / %.0f rpm (trim %+.0f)", flywheelRpm(), targetRpm(), rpmTrim));
        if (pinpoint != null) {
            Pose p = pinpoint.pose();
            panels.addData("Pinpoint", String.format("x %.1f  y %.1f in  heading %.0f deg", p.x(), p.y(), Math.toDegrees(p.heading())));
        }
        panels.update(telemetry);
    }

    private void stopAll() {
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, backLeft, frontRight, backRight, flywheel, turret, turretLift, fixedLift}) {
            m.setPower(0);
        }
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
