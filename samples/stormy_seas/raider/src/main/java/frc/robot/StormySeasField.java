package frc.robot;

import java.util.List;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

/** Exact 16-tag AprilTag layout for STORMY SEAS (game_2027), WPILib field frame (Blue wall X = 0). */
public final class StormySeasField {
    private StormySeasField() {}

    public static Field layout() {
        double pi = Math.PI;
        double halfPi = Math.PI * 0.5;
        return new Field(
                "STORMY SEAS",
                "2027",
                "STORMY SEAS",
                null,
                16.54,
                8.00,
                "FRC",
                List.of(
                        tag(1, 16.54, 5.673, 1.880, pi),
                        tag(2, 16.54, 2.327, 1.880, pi),
                        tag(3, 16.54, 7.372, 0.813, pi),
                        tag(4, 16.54, 0.628, 0.813, pi),
                        tag(5, 13.0705, 8.00, 0.610, -halfPi),
                        tag(6, 8.27, 6.6915, 1.118, halfPi),
                        tag(7, 10.708, 4.00, 0.457, 0.0),
                        tag(8, 5.832, 4.00, 0.457, pi),
                        tag(9, 0.0, 2.327, 1.880, 0.0),
                        tag(10, 0.0, 5.673, 1.880, 0.0),
                        tag(11, 0.0, 0.628, 0.813, 0.0),
                        tag(12, 0.0, 7.372, 0.813, 0.0),
                        tag(13, 3.4695, 0.0, 0.610, halfPi),
                        tag(14, 8.27, 1.3085, 1.118, -halfPi),
                        tag(15, 16.54, 4.00, 1.880, pi),
                        tag(16, 0.0, 4.00, 1.880, 0.0)));
    }

    private static FieldTag tag(int id, double x, double y, double z, double yawRad) {
        return new FieldTag(id, new Pose3d(x, y, z, new Rotation3d(0.0, 0.0, yawRad)));
    }
}
