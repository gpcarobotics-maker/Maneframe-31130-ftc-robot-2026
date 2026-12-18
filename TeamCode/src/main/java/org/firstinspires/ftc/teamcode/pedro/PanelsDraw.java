package org.firstinspires.ftc.teamcode.pedro;

import com.bylazar.field.FieldManager;
import com.bylazar.field.PanelsField;
import com.pedropathing.math.Pose;

/**
 * Draws the robot on the Panels field view (http://192.168.43.1:8001, Field tab).
 * Uses Panels' Pedro Pathing field layout: inches, 0 to 144 on each side.
 */
public class PanelsDraw {
    private static final double ROBOT_RADIUS_IN = 9; // an 18 in robot

    private static final FieldManager field = PanelsField.INSTANCE.getField();
    private static boolean ready = false;

    private static void init() {
        if (!ready) {
            field.setOffsets(PanelsField.INSTANCE.getPresets().getPEDRO_PATHING());
            ready = true;
        }
    }

    /** Robot as a circle with a line showing which way it faces. Call once per loop. */
    public static void robot(Pose pose, String color) {
        init();
        field.setStyle(PanelsField.INSTANCE.getTRANSPARENT(), color, 0.75);
        field.moveCursor(pose.x(), pose.y());
        field.circle(ROBOT_RADIUS_IN);
        field.moveCursor(pose.x(), pose.y());
        field.line(pose.x() + ROBOT_RADIUS_IN * Math.cos(pose.heading()),
                   pose.y() + ROBOT_RADIUS_IN * Math.sin(pose.heading()));
    }

    /** Send everything drawn since the last update. */
    public static void update() {
        init();
        field.update();
    }
}
