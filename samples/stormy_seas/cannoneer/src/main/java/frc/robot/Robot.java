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
 * STORMY SEAS Cannoneer specialist (Red 1 in the demo match).
 *
 * <p>Uses waypoint-sequenced autonomous routines during AUTO, TELEOP, and ENDGAME:
 * <ul>
 *   <li>AUTO: Clears Starting Line (+4 LEAVE), lines up at own High Target, fires all 3 preloaded Boulders.
 *   <li>TELEOP: Autonomously cycles between the external Boulder container pad, the East Enclosure Boulder row,
 *       and own High/Low Targets.
 *   <li>ENDGAME: Clears held Boulders (G409.B), presses THE PLANK's East end down, boards, and balances with Raider.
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
        isRed = MatchState.getAlliance().map(a -> a == Alliance.RED).orElse(true);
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
                launcherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.50, 5.67, Math.PI), 0.14, 0.08)) {
                    autoStep = 1;
                    stepTimerS = 0.0;
                }
            }
            case 1 -> {
                driveTo(mirrorIfRed(3.50, 5.67, Math.PI), 0.14, 0.08);
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.95);
                stepTimerS += 0.02;
                if (stepTimerS >= 2.8) {
                    autoStep = 2;
                    stepTimerS = 0.0;
                }
            }
            case 2 -> {
                // Step 2: Sweep East wing Boulders (y = 2.35..2.99 on Red => blue mirror y = 5.01..5.65)
                launcherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(5.40, 5.33, 0.0), 0.18, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.2) {
                        autoStep = 3;
                        stepTimerS = 0.0;
                    }
                }
            }
            default -> {
                intakeMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.50, 5.67, Math.PI), 0.16, 0.10)) {
                    launcherMotor.setThrottle(0.95);
                } else {
                    launcherMotor.setThrottle(0.0);
                }
            }
        }
    }

    @Override
    public void teleopInit() {
        isRed = MatchState.getAlliance().map(a -> a == Alliance.RED).orElse(true);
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
                launcherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(5.22, 7.45, Math.PI * 0.5), 0.20, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.4) {
                        teleopStep = 1;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 1 -> {
                launcherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(5.40, 5.33, 0.0), 0.20, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.2) {
                        teleopStep = 2;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 2 -> {
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.50, 5.67, Math.PI), 0.14, 0.08)) {
                    teleopStep = 3;
                    stepTimerS = 0.0;
                }
            }
            case 3 -> {
                driveTo(mirrorIfRed(3.50, 5.67, Math.PI), 0.14, 0.08);
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.95);
                stepTimerS += 0.02;
                if (stepTimerS >= 2.2) {
                    teleopStep = 4;
                    stepTimerS = 0.0;
                }
            }
            case 4 -> {
                launcherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(5.40, 2.67, 0.0), 0.20, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.2) {
                        teleopStep = 5;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 5 -> {
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.0);
                // 1.15 m from wall so parabolic arc hits dead-center of Corner Low Target (Z = 0.99..1.45 m)
                if (driveTo(mirrorIfRed(1.15, 7.37, Math.PI), 0.16, 0.08)) {
                    teleopStep = 6;
                    stepTimerS = 0.0;
                }
            }
            default -> {
                driveTo(mirrorIfRed(1.15, 7.37, Math.PI), 0.16, 0.08);
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.95);
                stepTimerS += 0.02;
                if (stepTimerS >= 2.0) {
                    teleopStep = 0;
                    stepTimerS = 0.0;
                }
            }
        }
    }

    private void runEndgameAutoRoutine() {
        intakeMotor.setThrottle(0.0);
        switch (endgameStep) {
            case 0 -> {
                plankArmMotor.setThrottle(0.0);
                driveTo(mirrorIfRed(3.50, 5.67, Math.PI), 0.25, 0.20);
                launcherMotor.setThrottle(0.95);
                stepTimerS += 0.02;
                if (stepTimerS >= 2.2) {
                    endgameStep = 1;
                    stepTimerS = 0.0;
                }
            }
            case 1 -> {
                // Line up dead-center outside the 1.8 m Plank boarding gate (y = 4.00)
                launcherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(5.10, 4.00, 0.0), 0.22, 0.15)) {
                    endgameStep = 2;
                    stepTimerS = 0.0;
                }
            }
            case 2 -> {
                // Drive straight through the gate to the Plank end and press down with plank arm
                launcherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(6.24, 4.00, 0.0), 0.20, 0.12)) {
                    plankArmMotor.setThrottle(0.95);
                    stepTimerS += 0.02;
                    if (stepTimerS >= 3.0) {
                        endgameStep = 3;
                        stepTimerS = 0.0;
                    }
                } else {
                    plankArmMotor.setThrottle(0.0);
                }
            }
            default -> {
                // Board THE PLANK straight along y = 4.00 and hold symmetrical balance with Raider
                launcherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(7.37, 4.00, 0.0), 0.14, 0.10)) {
                    holdStopped();
                }
            }
        }
    }

    @Override
    public void disabledInit() {
        holdStopped();
        intakeMotor.stopMotor();
        launcherMotor.stopMotor();
        plankArmMotor.stopMotor();
    }
}
