package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DistanceSensor;

/**
 * NEW ROBOT CHECK: run this FIRST on the new robot, wheels off the ground, hands clear.
 * It moves one thing at a time and shows every sensor, so each direction can be checked before BioBuzz TeleOp runs it.
 *
 * Controller 1:
 *   D-pad left / right ... pick what to move      Left stick up / down ... move it (the screen says what "up" must do)
 *   Options .............. set the pods' x, y and heading to 0
 * If something moves the wrong way, flip the setting shown on the screen, rebuild and check again.
 * The drive wheels have their own test: "Drive Wheel Test".
 */
@TeleOp(name = "New Robot Check", group = "Test")
public class NewRobotCheck extends LinearOpMode {

    // name in the Robot Configuration, most power allowed here, what stick UP must do, the setting to flip if it doesn't
    private static final String[][] THINGS = {
            {"turret", "0.2", "turn LEFT, seen from above", "Turret.REVERSED"},
            {"turretLift", "0.5", "carry a ball UP", "BioBuzzTeleOp.TURRET_LIFT_REVERSED"},
            {"fixedLift", "0.5", "carry a ball UP", "BioBuzzTeleOp.FIXED_LIFT_REVERSED"},
            {"flywheel", "0.25", "throw a ball UP and OUT", "BioBuzzTeleOp.FLYWHEEL_REVERSED"},
            {"intakeLeft", "0.6", "pull a ball IN", "BioBuzzTeleOp.INTAKE_LEFT_REVERSED"},
            {"intakeRight", "0.6", "pull a ball IN", "BioBuzzTeleOp.INTAKE_RIGHT_REVERSED"},
            {"laneFeeder", "0.6", "push a ball BACK into the fixed lift", "BioBuzzTeleOp.FEEDER_REVERSED"},
    };

    @Override
    public void runOpMode() {
        boolean[] reversed = {Turret.REVERSED, BioBuzzTeleOp.TURRET_LIFT_REVERSED, BioBuzzTeleOp.FIXED_LIFT_REVERSED,
                BioBuzzTeleOp.FLYWHEEL_REVERSED, BioBuzzTeleOp.INTAKE_LEFT_REVERSED, BioBuzzTeleOp.INTAKE_RIGHT_REVERSED,
                BioBuzzTeleOp.FEEDER_REVERSED};
        DcMotorSimple[] movers = new DcMotorSimple[THINGS.length];   // motors and continuous servos both take a power
        for (int i = 0; i < THINGS.length; i++) {
            DcMotorEx motor = hardwareMap.tryGet(DcMotorEx.class, THINGS[i][0]);
            if (motor != null) {
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(i == 3 ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
                movers[i] = motor;
            } else {
                movers[i] = hardwareMap.tryGet(CRServo.class, THINGS[i][0]);
            }
            if (movers[i] != null) movers[i].setDirection(reversed[i] ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        }
        Turret turret = new Turret(hardwareMap);   // only for its angle and home switch
        DistanceSensor handoff = hardwareMap.tryGet(DistanceSensor.class, "handoffColor");
        DistanceSensor lane = hardwareMap.tryGet(DistanceSensor.class, "laneColor");
        Pods pods = new Pods(hardwareMap, hardwareMap.get(DcMotorEx.class, "frontLeft"), hardwareMap.get(DcMotorEx.class, "backLeft"),
                hardwareMap.get(DcMotorEx.class, "frontRight"), hardwareMap.get(DcMotorEx.class, "backRight"));

        telemetry.addLine("New Robot Check ready. Wheels off the ground, hands clear, turret pointing forward. Press PLAY.");
        telemetry.update();
        waitForStart();

        int pick = 0;
        while (opModeIsActive()) {
            if (gamepad1.dpadRightWasPressed()) pick = (pick + 1) % THINGS.length;
            if (gamepad1.dpadLeftWasPressed()) pick = (pick + THINGS.length - 1) % THINGS.length;
            if (gamepad1.optionsWasPressed()) pods.reset();
            pods.update();

            double stick = Math.abs(gamepad1.left_stick_y) < 0.05 ? 0 : -gamepad1.left_stick_y;
            boolean tooFar = stick * turret.readDegrees() > 0 && Math.abs(turret.readDegrees()) > 150;   // keep off the hard stops
            for (int i = 0; i < movers.length; i++) {
                if (movers[i] != null) movers[i].setPower(i == pick && !(i == 0 && tooFar) ? stick * Double.parseDouble(THINGS[i][1]) : 0);
            }

            String[] t = THINGS[pick];
            telemetry.addData("Moving", movers[pick] == null ? t[0] + ": NOT IN THE CONFIGURATION" : t[0]);
            telemetry.addData("Stick UP must", t[2]);
            telemetry.addData("If not, flip", t[3]);
            if (movers[pick] instanceof DcMotorEx) {
                DcMotorEx m = (DcMotorEx) movers[pick];
                telemetry.addData("Encoder", "%d  (%.0f per second; must go UP with stick UP)", m.getCurrentPosition(), m.getVelocity());
            }
            telemetry.addLine();
            telemetry.addData("Turret", turret.fitted() ? String.format("%.1f deg (left is +; stops at 150 here)", turret.readDegrees()) : "not in the configuration");
            telemetry.addData("Home switch", !turret.hasHomeSwitch() ? "not in the configuration" : turret.homePressed() ? "PRESSED" : "not pressed");
            telemetry.addData("Hand-off sensor", handoff == null ? "not in the configuration" : String.format("%.1f mm", BioBuzzTeleOp.readMm(handoff)));
            telemetry.addData("Lane sensor", lane == null ? "not in the configuration" : String.format("%.1f mm", BioBuzzTeleOp.readMm(lane)));
            telemetry.addData("Pods", "x %.0f mm (push forward = up), y %.0f mm (push left = up)", pods.x, pods.y);
            telemetry.addData("Heading", pods.hasImu() ? String.format("%.0f deg (turn left = up)", Math.toDegrees(pods.heading)) : "no 'imu' in the configuration");
            telemetry.update();
        }
        for (DcMotorSimple m : movers) if (m != null) m.setPower(0);
        turret.stop();
    }
}
