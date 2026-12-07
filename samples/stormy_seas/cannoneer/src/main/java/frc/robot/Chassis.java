package frc.robot;

import com.ctre.phoenix6.CANBus;
import com.overture.lib.subsystems.swerve.ModuleWiring;
import com.overture.lib.subsystems.swerve.SwerveChassis;
import com.overture.lib.subsystems.swerve.SwerveChassisConfig;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/** OvertureLib swerve drivetrain for the STORMY SEAS Cannoneer sample robot. */
public class Chassis extends SwerveChassis {
    private static final double kDriveGearRatio = 7.03;
    private static final double kTurnGearRatio = 287.0 / 11.0;
    private static final double kWheelDiameterMeters = Units.inchesToMeters(4.0);
    private static final double kTrackXMeters = Units.inchesToMeters(22.25);
    private static final double kTrackYMeters = Units.inchesToMeters(21.75);

    public Chassis() {
        super(buildConfig());
        resetHeading();
    }

    private static SwerveChassisConfig buildConfig() {
        return SwerveChassisConfig.builder()
                .canBus(new CANBus("rio"))
                .pigeonId(13)
                .moduleGeometryMeters(kTrackXMeters, kTrackYMeters)
                .drivetrain(
                        DCMotor.getKrakenX60Foc(1),
                        DCMotor.getKrakenX44Foc(1),
                        kDriveGearRatio,
                        kTurnGearRatio,
                        kWheelDiameterMeters)
                .massKg(52.0)
                .centerOfMass(new Translation3d(0.0, 0.0, 0.20))
                .currentLimitsAmps(120.0, 60.0)
                .modules(
                        new ModuleWiring("Front Left", 4, 3, 12, 0.0),
                        new ModuleWiring("Front Right", 8, 7, 11, 0.0),
                        new ModuleWiring("Back Left", 2, 1, 9, 0.0),
                        new ModuleWiring("Back Right", 6, 5, 10, 0.0))
                .build();
    }
}
