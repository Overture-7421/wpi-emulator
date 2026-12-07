package frc.robot;

import com.overture.lib.robots.OvertureLoop;
import com.overture.lib.subsystems.vision.CameraConfig;
import com.overture.lib.subsystems.vision.OverVision;
import java.util.List;
import org.wpilib.drivers.motor.PWMSparkMax;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.util.Units;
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
    @SuppressWarnings("unused")
    private final OverVision vision = new OverVision(
            StormySeasField.layout(),
            chassis,
            new OverVision.Defaults(),
            List.of(
                    CameraConfig.photon(
                            "photon_left",
                            new Transform3d(0.28, 0.20, 0.35,
                                    new Rotation3d(0.0, Units.degreesToRadians(-15.0), Units.degreesToRadians(15.0)))),
                    CameraConfig.photon(
                            "photon_right",
                            new Transform3d(0.28, -0.20, 0.35,
                                    new Rotation3d(0.0, Units.degreesToRadians(-15.0), Units.degreesToRadians(-15.0))))));
    private final PWMSparkMax intakeMotor = new PWMSparkMax(0);
    private final PWMSparkMax launcherMotor = new PWMSparkMax(1);
    private final PWMSparkMax plankArmMotor = new PWMSparkMax(2);

    private boolean isRed = true;
    private int autoStep = 0;
    private int autoSettleTicks = 0;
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
        double vx = Math.max(-3.0, Math.min(3.0, dx * 2.4));
        double vy = Math.max(-3.0, Math.min(3.0, dy * 2.4));
        double omega = Math.max(-3.2, Math.min(3.2, dYaw * 3.2));
        chassis.setTargetSpeeds(chassis.fieldToRobotRelative(new ChassisVelocities(vx, vy, omega)));
        return dist <= posTolM && Math.abs(dYaw) <= yawTolRad;
    }

    private boolean isAimedAt(double targetYawRad) {
        Pose2d cur = chassis.getPoseOf(new Translation2d());
        double err = new Rotation2d(targetYawRad).minus(cur.getRotation()).getRadians();
        return Math.abs(err) < 0.15;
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
        autoSettleTicks = 0;
        stepTimerS = 0.0;
    }

    @Override
    public void autonomousPeriodic() {
        plankArmMotor.setThrottle(0.0);
        // Wait 15 ticks (0.3 s) so Pigeon2 receives the true post-reset spawn yaw before locking odometry
        if (autoSettleTicks < 15) {
            ++autoSettleTicks;
            syncStartPose();
            holdStopped();
            intakeMotor.setThrottle(0.0);
            launcherMotor.setThrottle(0.0);
            return;
        }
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
                Pose2d aim = mirrorIfRed(3.50, 5.67, Math.PI);
                driveTo(aim, 0.14, 0.08);
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(isAimedAt(aim.getRotation().getRadians()) ? 0.95 : 0.0);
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
                // Step 0: Move to open lane y = 0.65 (Red) / 7.35 (Blue) south of Gold Doubloons
                launcherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.50, 7.35, Math.PI), 0.25, 0.20)) {
                    teleopStep = 1;
                }
            }
            case 1 -> {
                // Step 1: Trigger external Boulder container pad along open lane (Red: X=11.32, Y=0.60)
                launcherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(5.22, 7.40, Math.PI * 0.5), 0.22, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.5) {
                        teleopStep = 2;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 2 -> {
                // Step 2: Sweep East wing Boulders cleanly from x = 11.35 (Red) without hitting the railing
                launcherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(5.20, 5.33, 0.0), 0.20, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.2) {
                        teleopStep = 3;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 3 -> {
                // Step 3: Return to High Target shooting spot (Red: 13.04, 2.33, yaw = 0)
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.50, 5.67, Math.PI), 0.14, 0.08)) {
                    teleopStep = 4;
                    stepTimerS = 0.0;
                }
            }
            case 4 -> {
                // Step 4: Fire Boulders into own High Target (strictly gated on facing own wall)
                Pose2d aim = mirrorIfRed(3.50, 5.67, Math.PI);
                driveTo(aim, 0.14, 0.08);
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(isAimedAt(aim.getRotation().getRadians()) ? 0.95 : 0.0);
                stepTimerS += 0.02;
                if (stepTimerS >= 2.2) {
                    teleopStep = 5;
                    stepTimerS = 0.0;
                }
            }
            case 5 -> {
                // Step 5: Pick up from upper East wing Boulders (Red: X=11.35, Y=5.33)
                launcherMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(5.20, 2.67, 0.0), 0.20, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.2) {
                        teleopStep = 6;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 6 -> {
                // Step 6: Line up on clear corner lane (Red: 13.50, 0.63 -> 15.20, 0.63, south of Gold stacks)
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.04, 7.37, Math.PI), 0.25, 0.15)) {
                    teleopStep = 7;
                }
            }
            case 7 -> {
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(1.30, 7.37, Math.PI), 0.18, 0.08)) {
                    teleopStep = 8;
                    stepTimerS = 0.0;
                }
            }
            default -> {
                // Step 8: Fire into Corner Low Target (strictly gated on facing own wall)
                Pose2d aim = mirrorIfRed(1.30, 7.37, Math.PI);
                driveTo(aim, 0.18, 0.08);
                intakeMotor.setThrottle(0.0);
                launcherMotor.setThrottle(isAimedAt(aim.getRotation().getRadians()) ? 0.95 : 0.0);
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
                // Turn to face own wall BEFORE firing any remaining held Boulders (G404 + G409.B)
                plankArmMotor.setThrottle(0.0);
                Pose2d aim = mirrorIfRed(3.50, 5.67, Math.PI);
                if (driveTo(aim, 0.25, 0.12)) {
                    launcherMotor.setThrottle(0.95);
                    stepTimerS += 0.02;
                    if (stepTimerS >= 2.0) {
                        endgameStep = 1;
                        stepTimerS = 0.0;
                    }
                } else {
                    launcherMotor.setThrottle(0.0);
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

    @Override
    public void disabledPeriodic() {
        if (autoStep == 0 && teleopStep == 0) {
            syncStartPose();
        }
    }
}
