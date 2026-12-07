package frc.robot;

import com.overture.lib.robots.OvertureLoop;
import com.overture.lib.utils.UtilityFunctions;
import org.wpilib.drivers.motor.PWMSparkMax;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

/**
 * STORMY SEAS Raider specialist (Blue 1 in the demo match).
 *
 * <p>Fully self-driving 180 s match director:
 * <ul>
 *   <li>AUTO (20 s): Leaves the starting line (+4) and launches preloaded stolen Gold Doubloons into the Blue Vault.
 *   <li>TELEOP (100 s): Crosses the Blue Corridor, steals Gold Doubloons from the Red side, and vaults them to raise Power-Up Flags 1-3.
 *   <li>ENDGAME (60 s): Clears held pieces (G409), presses/boards THE PLANK with Cannoneer to balance (+15 + Diamond unlock),
 *       then collects and vaults the unlocked Blue Diamond Doubloon (+8).
 * </ul>
 */
public class Robot extends TimedRobot {
    private static final double kFieldLengthM = 16.54;
    private static final double kFieldWidthM = 8.00;

    private final Chassis chassis = new Chassis();
    private final PWMSparkMax intakeMotor = new PWMSparkMax(0);
    private final PWMSparkMax vaultLauncherMotor = new PWMSparkMax(1);
    private final PWMSparkMax plankArmMotor = new PWMSparkMax(2);

    private boolean isRed = false;

    private Pose2d mirrorIfRed(double blueX, double blueY, double blueYawRad) {
        if (!isRed) return new Pose2d(blueX, blueY, new Rotation2d(blueYawRad));
        return new Pose2d(kFieldLengthM - blueX, kFieldWidthM - blueY, new Rotation2d(blueYawRad + Math.PI));
    }

    private void driveToward(Pose2d target) {
        Pose2d cur = chassis.getPoseOf(new Translation2d());
        double dx = target.getX() - cur.getX();
        double dy = target.getY() - cur.getY();
        double dYaw = target.getRotation().minus(cur.getRotation()).getRadians();
        double vx = Math.max(-2.6, Math.min(2.6, dx * 2.2));
        double vy = Math.max(-2.6, Math.min(2.6, dy * 2.2));
        double omega = Math.max(-3.0, Math.min(3.0, dYaw * 3.0));
        chassis.setTargetSpeeds(chassis.fieldToRobotRelative(new ChassisVelocities(vx, vy, omega)));
    }

    private void syncStartPose() {
        isRed = UtilityFunctions.isRedAlliance();
        // Matches game_2027 legalStartPresets for station 1 (Blue1 = (2.44, 6.0, 0), Red1 = (14.10, 2.0, pi))
        chassis.resetOdometry(mirrorIfRed(2.44, 6.0, 0.0));
    }

    @Override
    public void robotPeriodic() {
        OvertureLoop.run();
    }

    @Override
    public void autonomousInit() {
        syncStartPose();
    }

    @Override
    public void autonomousPeriodic() {
        double rem = Timer.getMatchTime();
        double elapsed = rem >= 0.0 ? Math.max(0.0, 20.0 - rem) : 0.0;
        plankArmMotor.setThrottle(0.0);
        if (elapsed < 6.0) {
            // Clear starting line (+4 LEAVE) and align at Blue Vault (X=3.47, Y=0.75 facing -Y)
            driveToward(mirrorIfRed(3.47, 0.85, -Math.PI * 0.5));
            intakeMotor.setThrottle(0.0);
            vaultLauncherMotor.setThrottle(0.0);
        } else {
            // Launch preloaded Gold Doubloons over the guardrail into Blue Vault
            driveToward(mirrorIfRed(3.47, 0.85, -Math.PI * 0.5));
            intakeMotor.setThrottle(0.0);
            vaultLauncherMotor.setThrottle(0.95);
        }
    }

    @Override
    public void teleopInit() {
        isRed = UtilityFunctions.isRedAlliance();
    }

    @Override
    public void teleopPeriodic() {
        double rem = Timer.getMatchTime();
        if (rem < 0.0) rem = 120.0;

        if (rem > 60.0) {
            // TELEOP (160 -> 60 s remaining): Raid opposing Gold Doubloons via Blue Corridor -> Blue Vault
            plankArmMotor.setThrottle(0.0);
            double phase = (160.0 - rem) % 28.0;
            if (phase < 7.0) {
                // Transit Blue Corridor (Y ~= 6.9) toward opposing side
                driveToward(mirrorIfRed(11.5, 6.9, 0.0));
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
            } else if (phase < 14.0) {
                // Intake opposing Gold Doubloons (Red side X ~= 15.0, Y ~= 6.2)
                driveToward(mirrorIfRed(14.8, 6.2, 0.0));
                intakeMotor.setThrottle(0.90);
                vaultLauncherMotor.setThrottle(0.0);
            } else if (phase < 22.0) {
                // Return through Blue Corridor to Blue Vault
                driveToward(mirrorIfRed(3.47, 0.90, -Math.PI * 0.5));
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
            } else {
                // Launch stolen Gold Doubloons into Blue Vault
                driveToward(mirrorIfRed(3.47, 0.85, -Math.PI * 0.5));
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.95);
            }
        } else {
            // ENDGAME (60 -> 0 s remaining): Coopertition Plank balance + Blue Diamond retrieval
            double egElapsed = 60.0 - rem;
            if (egElapsed < 5.0) {
                // Dump any held Doubloons into Vault before boarding THE PLANK (G409.B)
                driveToward(mirrorIfRed(3.47, 0.85, -Math.PI * 0.5));
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.95);
                plankArmMotor.setThrottle(0.0);
            } else if (egElapsed < 14.0) {
                // Approach Blue end of THE PLANK and press down with plank arm
                driveToward(mirrorIfRed(6.20, 4.0, 0.0));
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.90);
            } else if (egElapsed < 32.0) {
                // Board THE PLANK and balance symmetrically with Cannoneer
                driveToward(mirrorIfRed(7.37, 4.0, 0.0));
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
            } else if (egElapsed < 44.0) {
                // Disembark to collect the unlocked Blue Diamond Doubloon (8.27, 2.81)
                driveToward(mirrorIfRed(8.27, 2.81, -Math.PI * 0.5));
                intakeMotor.setThrottle(0.90);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
            } else {
                // Deliver unlocked Blue Diamond Doubloon to Blue Vault (+8 pts)
                driveToward(mirrorIfRed(3.47, 0.85, -Math.PI * 0.5));
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.95);
                plankArmMotor.setThrottle(0.0);
            }
        }
    }

    @Override
    public void disabledInit() {
        chassis.setTargetSpeeds(new ChassisVelocities(0, 0, 0));
        intakeMotor.stopMotor();
        vaultLauncherMotor.stopMotor();
        plankArmMotor.stopMotor();
    }
}
