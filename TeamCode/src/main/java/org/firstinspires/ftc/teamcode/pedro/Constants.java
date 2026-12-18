package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Algorithm;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro Pathing 3 settings for our robot: drivetrain, Pinpoint odometry, and the Foresight follower.
 *
 * HOW TO FILL THIS IN (do it once on the real robot, in this order):
 *   1. Robot Configuration on the Driver Hub: the four drive motors are frontLeft, frontRight,
 *      backLeft, backRight (same as the TeleOp), and the goBILDA Pinpoint is "pinpoint".
 *   2. Deploy, then on the Driver Hub pick the "Pedro-Tuning" OpMode and open
 *      http://192.168.43.1:10158 on a laptop connected to the robot's Wi-Fi.
 *   3. Run the tuners in order (see Tuning.java). Each one ends with a block of Java code.
 *      Paste each block over the matching setting below.
 *   4. After the Foresight Tuner, set TUNED to true. Until then "Pedro Auto" will not move
 *      the robot, so use "Auto (Timed backup)" in matches.
 */
public class Constants {

    /** Set to true only after the Foresight Tuner values below are pasted in. */
    public static final boolean TUNED = false;

    // ---------- 1. Drivetrain (Mecanum Tuner checks these) ----------
    // Names and directions copied from the TeleOp "Mecanum Drive (PS5)", which drives correctly.
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("frontLeft");
        c.frontRightName.set("frontRight");
        c.backLeftName.set("backLeft");
        c.backRightName.set("backRight");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    // ---------- 2. Pinpoint odometry (Pinpoint Tuner fills these in) ----------
    // Starting values come from the BioBuzz CAD: goBILDA Swingarm pods, forward pod 20 mm left of
    // center, strafe pod 145 mm behind center. The Pinpoint Tuner measures the real directions and
    // offsets; paste its result over this block.
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_SWINGARM_POD);
        c.xPodOffset.set(0.79);   // forward pod: inches LEFT of center (from CAD, measure to confirm)
        c.yPodOffset.set(-5.71);  // strafe pod: inches FORWARD of center (negative = behind, from CAD)
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // ---------- 3. Foresight follower (Foresight Tuner fills these in) ----------
    // PLACEHOLDERS ONLY. These are not real gains. Replace the whole block with the code the
    // Foresight Tuner prints, then set TUNED = true above.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.1);
                Controller secondaryTranslationalForward = Controller.proportional(0.1);
                Controller primaryTranslationalLateral = Controller.proportional(0.1);
                Controller secondaryTranslationalLateral = Controller.proportional(0.1);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01));
                c.brake.set(Controller.proportionalFeedforward(0.01));

                c.headingFeedback.set(Controller.proportional(1.0));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.1, 0.01));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1, 0.1));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.01, 0.01));

                c.maxAchievableForwardVelocity.set(40.0);
                c.maxAchievableStrafeVelocity.set(30.0);
                c.naturalForwardDeceleration.set(30.0);
                c.naturalStrafeDeceleration.set(30.0);
            }
    );

    // ---------- Builders used by the autos and tuners ----------
    public static Drivetrain drivetrain(HardwareMap hardwareMap) {
        return new Mecanum(hardwareMap, drivetrainConfig);
    }

    public static Localizer localizer(HardwareMap hardwareMap) {
        return new PinpointLocalizer(hardwareMap, localizerConfig);
    }

    public static Algorithm algorithm() {
        return new Foresight(foresightConfig);
    }

    /** The path follower: Pinpoint for position, mecanum wheels for driving, Foresight for control. */
    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(localizer(hardwareMap), drivetrain(hardwareMap), algorithm());
    }
}
