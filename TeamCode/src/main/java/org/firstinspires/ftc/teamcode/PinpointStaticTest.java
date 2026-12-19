package org.firstinspires.ftc.teamcode;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * PINPOINT STATIC TEST: the odometry pods sit still, and the Pinpoint should read (almost) zero the whole time.
 * Press INIT (keep everything still while it calibrates), then PLAY. No controller needed.
 * It zeroes the Pinpoint, then watches for TEST_SEC seconds and shows how far X, Y and heading drift
 * and how many encoder counts each pod moved. At the end it says PASS or CHECK.
 * The numbers are also written to the robot log (tag ODOSTATIC) once a second.
 *
 * Needs a configuration with the goBILDA Pinpoint named "pinpoint" (thefinalconfig: Control Hub I2C bus 0).
 */
@Configurable
@TeleOp(name = "Pinpoint Static Test", group = "Test")
public class PinpointStaticTest extends LinearOpMode {

    public static String DEVICE_NAME = "pinpoint";
    public static double TEST_SEC = 30.0;
    public static double MAX_DRIFT_IN = 0.25;      // pass if X and Y stay within this
    public static double MAX_DRIFT_DEG = 0.5;      // pass if heading stays within this
    public static double X_OFFSET_MM = -20.0;      // forward pod 20 mm left of center (from CAD)
    public static double Y_OFFSET_MM = -145.0;     // strafe pod 145 mm behind center (from CAD)

    @Override
    public void runOpMode() {
        GoBildaPinpointDriver pp = hardwareMap.get(GoBildaPinpointDriver.class, DEVICE_NAME);
        pp.setOffsets(X_OFFSET_MM, Y_OFFSET_MM, DistanceUnit.MM);
        pp.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        pp.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.FORWARD);
        pp.resetPosAndIMU();   // calibrates the IMU: keep still
        sleep(500);

        while (opModeInInit()) {
            pp.update();
            telemetry.addLine("Keep the pods and the Pinpoint still, then press PLAY.");
            telemetry.addData("Status", pp.getDeviceStatus());
            telemetry.addData("Pinpoint rate", "%.0f Hz", pp.getFrequency());
            telemetry.addData("Encoder X / Y", "%d / %d", pp.getEncoderX(), pp.getEncoderY());
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) return;

        pp.resetPosAndIMU();
        sleep(500);
        pp.update();
        int ex0 = pp.getEncoderX(), ey0 = pp.getEncoderY();
        double maxX = 0, maxY = 0, maxH = 0; int maxEx = 0, maxEy = 0;
        ElapsedTime t = new ElapsedTime(); double nextLog = 0;
        RobotLog.ii("ODOSTATIC", "start: status=%s rate=%.0fHz encX=%d encY=%d", pp.getDeviceStatus(), pp.getFrequency(), ex0, ey0);

        while (opModeIsActive() && t.seconds() < TEST_SEC) {
            pp.update();
            double x = pp.getPosX(DistanceUnit.INCH), y = pp.getPosY(DistanceUnit.INCH), h = pp.getHeading(AngleUnit.DEGREES);
            int dex = pp.getEncoderX() - ex0, dey = pp.getEncoderY() - ey0;
            maxX = Math.max(maxX, Math.abs(x)); maxY = Math.max(maxY, Math.abs(y)); maxH = Math.max(maxH, Math.abs(h));
            maxEx = Math.max(maxEx, Math.abs(dex)); maxEy = Math.max(maxEy, Math.abs(dey));
            if (t.seconds() >= nextLog) {
                RobotLog.ii("ODOSTATIC", "t=%.0fs x=%.3fin y=%.3fin h=%.3fdeg dEncX=%d dEncY=%d status=%s", t.seconds(), x, y, h, dex, dey, pp.getDeviceStatus());
                nextLog += 1.0;
            }
            telemetry.addData("Time", "%.0f / %.0f s", t.seconds(), TEST_SEC);
            telemetry.addData("X / Y", "%.3f / %.3f in", x, y);
            telemetry.addData("Heading", "%.3f deg", h);
            telemetry.addData("Encoder counts moved X / Y", "%d / %d", dex, dey);
            telemetry.addData("Worst so far", "X %.3f  Y %.3f in  H %.3f deg", maxX, maxY, maxH);
            telemetry.addData("Status", pp.getDeviceStatus());
            telemetry.update();
        }

        boolean pass = maxX <= MAX_DRIFT_IN && maxY <= MAX_DRIFT_IN && maxH <= MAX_DRIFT_DEG;
        String result = String.format("%s: worst X %.3f in, Y %.3f in, heading %.3f deg, encoder counts X %d, Y %d",
                pass ? "PASS" : "CHECK", maxX, maxY, maxH, maxEx, maxEy);
        RobotLog.ii("ODOSTATIC", "result " + result);
        while (opModeIsActive()) {
            telemetry.addLine(result);
            telemetry.addLine(pass ? "The Pinpoint held still." : "Something moved or drifted: see the numbers above.");
            telemetry.update();
            sleep(200);
        }
    }
}
