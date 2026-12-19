package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * BIOBUZZ TELEOP (see setup/WIRING.txt for where everything plugs in).
 *
 * Ball path: intake band drum -> fixed lift -> turret lift -> flywheel (two 90 mm grip wheels, fixed hood).
 * No color sensors for now: the operator picks the ball type (flywheel speed) and stages the ball by hand.
 * No turret turning for now: the turret motor and its home switch are off the robot, so the launcher
 * always points straight ahead. Aim by turning the robot.
 *
 * CONTROLLER 1 (driver)
 *   Left stick ........ drive and strafe          Right stick X .. turn
 *   R1 (hold) ......... slow mode (40%)
 *   (Robot-centric only: the Pinpoint and field-centric are removed for now.)
 *
 * CONTROLLER 2 (operator)
 *   L2 (hold) ......... intake: band drum + fixed lift
 *   Cross (hold) ...... stage: turret lift slowly brings a ball up toward the flywheel
 *   L1 (hold) ......... unjam: everything runs backward
 *   R1 (hold) ......... spin the flywheel up without shooting
 *   R2 (hold) ......... SHOOT: spins up, then feeds once the flywheel is at speed
 *   Square / Circle ... flywheel speed for POLLEN / NECTAR (starts on POLLEN)
 *   D-pad up / down ... flywheel speed +/- 50 rpm for both balls
 *   Controller 2 rumbles when the flywheel is at speed.
 *
 * Change the numbers in the TUNE section and rebuild to adjust.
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

    // Intake band drum (two continuous servos, mirrored)
    public static double INTAKE_POWER = 1.0;
    public static boolean INTAKE_LEFT_REVERSED = true;
    public static boolean INTAKE_RIGHT_REVERSED = false;

    // Lifts (HD Hex motors, power 0 to 1)
    public static double FIXED_LIFT_POWER = 1.0;
    public static double TURRET_LIFT_STAGE_POWER = 0.5;   // bringing a ball up to the waiting spot
    public static double TURRET_LIFT_FEED_POWER = 1.0;    // pushing the waiting ball into the flywheel
    public static boolean FIXED_LIFT_REVERSED = true;     // true: runs the right way on the robot (confirmed 2026-12-19)
    public static boolean TURRET_LIFT_REVERSED = true;    // true: it ran backwards on the robot (2026-12-19)

    // Flywheel (rpm at the grip wheels; HD Hex + 3:1 UltraPlanetary, belted 1:1, about 2070 rpm free)
    public static double POLLEN_RPM = 1750;
    public static double NECTAR_RPM = 1850;
    public static double RPM_READY_BAND = 60;    // at speed when within this many rpm
    public static double RPM_BOOST_BELOW = 150;  // full power until this close, then the hub's PIDF
    public static boolean FLYWHEEL_REVERSED = false;

    // ================= FIXED NUMBERS (from the parts) =================
    private static final double HD_HEX_TICKS_PER_REV = 28;           // encoder on the motor, before the gearbox
    private static final double ULTRA_3 = 84.0 / 29.0;                // "3:1" cartridge, really 2.89:1
    private static final double FLYWHEEL_TICKS_PER_REV = HD_HEX_TICKS_PER_REV * ULTRA_3;
    private static final double FLYWHEEL_FREE_TICKS_PER_SEC = 6000.0 / 60.0 * HD_HEX_TICKS_PER_REV;

    // ================= HARDWARE =================
    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    private DcMotorEx flywheel, turretLift, fixedLift;
    private CRServo intakeLeft, intakeRight;

    // State
    private double rpmTrim = 0;
    private boolean wasAtSpeed = false;
    private boolean nectarMode = false;        // flywheel speed: false = POLLEN, true = NECTAR

    @Override
    public void runOpMode() {
        initHardware();

        telemetry.addLine("BioBuzz TeleOp ready. Press PLAY.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            drive();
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
        frontLeft.setDirection(FRONT_LEFT_DIR);
        backLeft.setDirection(BACK_LEFT_DIR);
        frontRight.setDirection(FRONT_RIGHT_DIR);
        backRight.setDirection(BACK_RIGHT_DIR);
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
    }

    // ---------------------------------------------------------------- drive (controller 1)
    private void drive() {
        double y  = -gamepad1.left_stick_y;   // forward
        double x  =  gamepad1.left_stick_x;   // right
        double rx =  gamepad1.right_stick_x;  // turn right

        double scale = gamepad1.right_bumper ? SLOW_MODE : 1.0;
        double d = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        frontLeft.setPower(scale * (y + x + rx) / d);
        backLeft.setPower(scale * (y - x + rx) / d);
        frontRight.setPower(scale * (y - x - rx) / d);
        backRight.setPower(scale * (y + x - rx) / d);
    }

    // ---------------------------------------------------------------- intake, lifts, flywheel (controller 2)
    private double targetRpm() {
        return (nectarMode ? NECTAR_RPM : POLLEN_RPM) + rpmTrim;
    }

    private double flywheelRpm() {
        return flywheel.getVelocity() / FLYWHEEL_TICKS_PER_REV * 60.0;
    }

    private void ballPath() {
        if (gamepad2.dpadUpWasPressed()) rpmTrim += 50;
        if (gamepad2.dpadDownWasPressed()) rpmTrim -= 50;
        if (gamepad2.squareWasPressed()) nectarMode = false;
        if (gamepad2.circleWasPressed()) nectarMode = true;
        boolean stage = gamepad2.cross;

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
            } else if (stage) {
                lift = TURRET_LIFT_STAGE_POWER;                   // operator brings a ball up by hand
            }
        }
        intakeLeft.setPower(drum);
        intakeRight.setPower(drum);
        fixedLift.setPower(fixed);
        turretLift.setPower(lift);
    }

    // ---------------------------------------------------------------- screen (Driver Hub)
    private void show() {
        telemetry.addData("Ball type", nectarMode ? "NECTAR (Square = POLLEN)" : "POLLEN (Circle = NECTAR)");
        telemetry.addData("Flywheel", String.format("%.0f / %.0f rpm (trim %+.0f)", flywheelRpm(), targetRpm(), rpmTrim));
        telemetry.update();
    }

    private void stopAll() {
        for (DcMotorEx m : new DcMotorEx[]{frontLeft, backLeft, frontRight, backRight, flywheel, turretLift, fixedLift}) {
            m.setPower(0);
        }
        intakeLeft.setPower(0);
        intakeRight.setPower(0);
    }
}
