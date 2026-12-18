package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;

import org.firstinspires.ftc.teamcode.pedro.procedures.ForesightTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.MecanumTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.PinpointTuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.Tests;

/**
 * Pedro Pathing tuners. They run in a web page, not on the Driver Hub screen:
 *   1. Deploy, then pick the "Pedro-Tuning" OpMode on the Driver Hub and press INIT.
 *   2. On a laptop joined to the robot's Wi-Fi, open http://192.168.43.1:10158
 *   3. Run them in this order. Each tuner ends with Java code: paste it into Constants.java.
 *
 * Give the robot about 2 m (6 ft) of clear floor for the Pinpoint and Foresight tuners.
 */
public class Tuning {

    @Tuner(name = "1. Mecanum Tuner (motor directions)")
    public static Procedure mecanum() {
        return new MecanumTuner();
    }

    @Tuner(name = "2. Pinpoint Tuner (pod directions and offsets)")
    public static Procedure pinpoint() {
        return new PinpointTuner(Constants::drivetrain);
    }

    @Tuner(name = "3. Foresight Tuner (follower gains)")
    public static Procedure foresight() {
        return new ForesightTuner(Constants::localizer, Constants::drivetrain);
    }

    @Tuner(name = "4. Tests (line, curve, hold, localization)")
    public static Procedure tests() {
        return new Tests(Constants::drivetrain, Constants::localizer, Constants::algorithm);
    }
}
