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
 * STORMY SEAS Cannoneer specialist (Red 1 in the demo match).
 *
 * <p>Fully self-driving 180 s match director:
 * <ul>
 *   <li>AUTO (20 s): Leaves the starting line (+4), aims at own Alliance Wall High &amp; Low targets and fires preloaded Boulders.
 *   <li>TELEOP (100 s): Triggers the external Boulder container, collects field Boulders, and scores into own wall targets.
 *   <li>ENDGAME (60 s): Empties held pieces (G409), presses THE PLANK's Red end down with the plank arm, boards to balance with Raider,
 *       then retrieves the unlocked Red Diamond Doubloon.
 * </ul>
 */
public class Robot extends TimedRobot {
    private static final double kFieldLengthM = 16.54;
    private static final double kFieldWidthM = 8.00;

    private final Chassis chassis = new Chassis();
    private final PWMSparkMax intakeMotor = new PWMSparkMax(0);
    private final PWMSparkMax launcherMotor = new PWMSparkMax(1);
    private final PWMSparkMax plankArmMotor = new PWMSparkMax(2);

    private boolean isRed = true;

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
        if (elapsed < 5.0) {
            // Clear starting line (+4 LEAVE) and line up facing own wall High Target
            driveToward(mirrorIfRed(3.8, 2.33, Math.PI));
            intakeMotor.setThrottle(0.0);
            launcherMotor.setThrottle(0.0);
        } else if (elapsed < 12.0) {
            // Fire preloaded Boulders into own wall High Target
            driveToward(mirrorIfRed(3.6, 2.33, Math.PI));
            intakeMotor.setThrottle(0.0);
            launcherMotor.setThrottle(0.95);
        } else {
            // Shift toward corner Low Target for remaining shots
            driveToward(mirrorIfRed(3.2, 0.65, Math.PI));
            intakeMotor.setThrottle(0.75);
            launcherMotor.setThrottle(0.85);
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
            // TELEOP (160 -> 60 s remaining): cycle between container/enclosure Boulders and own wall targets
            plankArmMotor.setThrottle(0.0);
            double phase = (160.0 - rem) % 24.0;
            if (phase < 6.0) {
                // Trigger container pad (Red half low-Y container at X=11.32, Y=0.25)
                driveToward(mirrorIfRed(5.22, 7.70, Math.PI * 0.5));
                intakeMotor.setThrottle(0.85);
                launcherMotor.setThrottle(0.0);
            } else if (phase < 14.0) {
                // Sweep Boulders along enclosure edge
                driveToward(mirrorIfRed(5.70, 3.20, 0.0));
                intakeMotor.setThrottle(0.85);
                launcherMotor.setThrottle(0.0);
            } else {
                // Return to shooting spot and launch at own Alliance Wall High Target
                driveToward(mirrorIfRed(3.6, 2.33, Math.PI));
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.95);
            }
        } else {
            // ENDGAME (60 -> 0 s remaining): Coopertition Plank choreography!
            double egElapsed = 60.0 - rem;
            intakeMotor.setThrottle(0.0);
            if (egElapsed < 5.0) {
                // Clear any remaining held Boulders before approaching THE PLANK (G409.B)
                driveToward(mirrorIfRed(4.2, 4.0, Math.PI));
                launcherMotor.setThrottle(0.95);
                plankArmMotor.setThrottle(0.0);
            } else if (egElapsed < 14.0) {
                // Approach own end of THE PLANK and activate plank-press arm to tilt deck down
                driveToward(mirrorIfRed(6.20, 4.0, 0.0));
                launcherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.90);
            } else if (egElapsed < 40.0) {
                // Drive onto THE PLANK and hold balance position symmetrically with Raider
                driveToward(mirrorIfRed(7.37, 4.0, 0.0));
                launcherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
            } else {
                // Hold steady on THE PLANK until match end
                driveToward(mirrorIfRed(7.37, 4.0, 0.0));
                launcherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
            }
        }
    }

    @Override
    public void disabledInit() {
        chassis.setTargetSpeeds(new ChassisVelocities(0, 0, 0));
        intakeMotor.stopMotor();
        launcherMotor.stopMotor();
        plankArmMotor.stopMotor();
    }
}
