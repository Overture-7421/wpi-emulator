package frc.robot;

import com.overture.lib.robots.OvertureLoop;
import org.wpilib.drivers.motor.PWMSparkMax;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.system.Timer;

/**
 * STORMY SEAS Raider specialist (Blue 1 in the demo match).
 *
 * <p>Uses waypoint-sequenced autonomous routines during AUTO, TELEOP, and ENDGAME:
 * <ul>
 *   <li>AUTO: Clears Starting Line (+4 LEAVE), lines up at Blue Vault, launches all 3 preloaded stolen Gold Doubloons.
 *   <li>TELEOP: Autonomously transits the clear upper lane of Blue Corridor (Y=7.30, avoiding Crow's Nest),
 *       steals opposing Gold Doubloons, and returns to launch them into Blue Vault to raise Power-Up Flags 1-3.
 *   <li>ENDGAME: Clears held Doubloons (G409.B), presses &amp; boards THE PLANK to balance with Cannoneer,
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
    private int autoStep = 0;
    private int teleopStep = 0;
    private int endgameStep = 0;
    private double stepTimerS = 0.0;

    private Pose2d mirrorIfRed(double blueX, double blueY, double blueYawRad) {
        if (!isRed) return new Pose2d(blueX, blueY, new Rotation2d(blueYawRad));
        return new Pose2d(kFieldLengthM - blueX, kFieldWidthM - blueY, new Rotation2d(blueYawRad + Math.PI));
    }

    private boolean driveTo(Pose2d target, double posTolM, double yawTolRad) {
        Pose2d cur = chassis.getPoseOf(new Translation2d());
        double dx = target.getX() - cur.getX();
        double dy = target.getY() - cur.getY();
        double dist = Math.hypot(dx, dy);
        double dYaw = target.getRotation().minus(cur.getRotation()).getRadians();
        double vx = Math.max(-2.4, Math.min(2.4, dx * 2.0));
        double vy = Math.max(-2.4, Math.min(2.4, dy * 2.0));
        double omega = Math.max(-2.8, Math.min(2.8, dYaw * 3.0));
        chassis.setTargetSpeeds(chassis.fieldToRobotRelative(new ChassisVelocities(vx, vy, omega)));
        return dist <= posTolM && Math.abs(dYaw) <= yawTolRad;
    }

    private void holdStopped() {
        chassis.setTargetSpeeds(new ChassisVelocities(0.0, 0.0, 0.0));
    }

    private void syncStartPose() {
        isRed = MatchState.getAlliance().map(a -> a == Alliance.RED).orElse(false);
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
        autoStep = 0;
        stepTimerS = 0.0;
    }

    @Override
    public void autonomousPeriodic() {
        plankArmMotor.setThrottle(0.0);
        switch (autoStep) {
            case 0 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.47, 1.00, -Math.PI * 0.5), 0.16, 0.08)) {
                    autoStep = 1;
                    stepTimerS = 0.0;
                }
            }
            default -> {
                driveTo(mirrorIfRed(3.47, 1.00, -Math.PI * 0.5), 0.16, 0.08);
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.95);
            }
        }
    }

    @Override
    public void teleopInit() {
        isRed = MatchState.getAlliance().map(a -> a == Alliance.RED).orElse(false);
        teleopStep = 0;
        endgameStep = 0;
        stepTimerS = 0.0;
    }

    @Override
    public void teleopPeriodic() {
        double rem = Timer.getMatchTime();
        if (rem < 0.0) rem = 120.0;

        if (rem > 60.0) {
            runTeleopAutoRoutine();
        } else {
            runEndgameAutoRoutine();
        }
    }

    private void runTeleopAutoRoutine() {
        plankArmMotor.setThrottle(0.0);
        switch (teleopStep) {
            case 0 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(4.60, 7.30, 0.0), 0.25, 0.20)) {
                    teleopStep = 1;
                }
            }
            case 1 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(11.80, 7.30, 0.0), 0.25, 0.20)) {
                    teleopStep = 2;
                }
            }
            case 2 -> {
                vaultLauncherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(14.90, 6.25, 0.0), 0.22, 0.18)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.4) {
                        teleopStep = 3;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 3 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(11.80, 7.30, Math.PI), 0.25, 0.20)) {
                    teleopStep = 4;
                }
            }
            case 4 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(4.50, 7.30, -Math.PI * 0.5), 0.25, 0.20)) {
                    teleopStep = 5;
                }
            }
            case 5 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.47, 1.00, -Math.PI * 0.5), 0.16, 0.08)) {
                    teleopStep = 6;
                    stepTimerS = 0.0;
                }
            }
            default -> {
                driveTo(mirrorIfRed(3.47, 1.00, -Math.PI * 0.5), 0.16, 0.08);
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.95);
                stepTimerS += 0.02;
                if (stepTimerS >= 2.2) {
                    teleopStep = 0;
                    stepTimerS = 0.0;
                }
            }
        }
    }

    private void runEndgameAutoRoutine() {
        switch (endgameStep) {
            case 0 -> {
                intakeMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.47, 1.00, -Math.PI * 0.5), 0.22, 0.15)) {
                    vaultLauncherMotor.setThrottle(0.95);
                    stepTimerS += 0.02;
                    if (stepTimerS >= 2.0) {
                        endgameStep = 1;
                        stepTimerS = 0.0;
                    }
                } else {
                    vaultLauncherMotor.setThrottle(0.0);
                }
            }
            case 1 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(6.24, 4.00, 0.0), 0.18, 0.10)) {
                    plankArmMotor.setThrottle(0.95);
                    stepTimerS += 0.02;
                    if (stepTimerS >= 3.0) {
                        endgameStep = 2;
                        stepTimerS = 0.0;
                    }
                } else {
                    plankArmMotor.setThrottle(0.0);
                }
            }
            case 2 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(7.37, 4.00, 0.0), 0.14, 0.10)) {
                    holdStopped();
                    stepTimerS += 0.02;
                    if (stepTimerS >= 12.0) {
                        endgameStep = 3;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 3 -> {
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(8.27, 2.81, -Math.PI * 0.5), 0.20, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.2) {
                        endgameStep = 4;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 4 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.47, 1.00, -Math.PI * 0.5), 0.16, 0.08)) {
                    endgameStep = 5;
                    stepTimerS = 0.0;
                }
            }
            default -> {
                driveTo(mirrorIfRed(3.47, 1.00, -Math.PI * 0.5), 0.16, 0.08);
                intakeMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.95);
            }
        }
    }

    @Override
    public void disabledInit() {
        holdStopped();
        intakeMotor.stopMotor();
        vaultLauncherMotor.stopMotor();
        plankArmMotor.stopMotor();
    }
}
