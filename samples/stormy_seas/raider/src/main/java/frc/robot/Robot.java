package frc.robot;

import com.overture.lib.robots.OvertureLoop;
import com.overture.lib.subsystems.vision.CameraConfig;
import com.overture.lib.subsystems.vision.LimelightModel;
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
    @SuppressWarnings("unused")
    private final OverVision vision = new OverVision(
            StormySeasField.layout(),
            chassis,
            new OverVision.Defaults(),
            List.of(
                    CameraConfig.limelight(
                            "limelight-left",
                            new Transform3d(0.28, 0.20, 0.35,
                                    new Rotation3d(0.0, Units.degreesToRadians(-15.0), Units.degreesToRadians(15.0))))
                            .withModel(LimelightModel.LL4),
                    CameraConfig.limelight(
                            "limelight-right",
                            new Transform3d(0.28, -0.20, 0.35,
                                    new Rotation3d(0.0, Units.degreesToRadians(-15.0), Units.degreesToRadians(-15.0))))
                            .withModel(LimelightModel.LL4)));
    private final PWMSparkMax intakeMotor = new PWMSparkMax(0);
    private final PWMSparkMax vaultLauncherMotor = new PWMSparkMax(1);
    private final PWMSparkMax plankArmMotor = new PWMSparkMax(2);

    private boolean isRed = false;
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
            vaultLauncherMotor.setThrottle(0.0);
            return;
        }
        switch (autoStep) {
            case 0 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.47, 0.80, -Math.PI * 0.5), 0.16, 0.08)) {
                    autoStep = 1;
                    stepTimerS = 0.0;
                }
            }
            default -> {
                driveTo(mirrorIfRed(3.47, 0.80, -Math.PI * 0.5), 0.16, 0.08);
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
                if (driveTo(mirrorIfRed(15.45, 6.25, 0.0), 0.28, 0.20)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.6) {
                        teleopStep = 3;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 3 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(11.80, 7.30, Math.PI), 0.30, 0.25)) {
                    teleopStep = 4;
                }
            }
            case 4 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(4.50, 7.30, -Math.PI * 0.5), 0.30, 0.25)) {
                    teleopStep = 5;
                }
            }
            case 5 -> {
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.47, 0.80, -Math.PI * 0.5), 0.16, 0.08)) {
                    teleopStep = 6;
                    stepTimerS = 0.0;
                }
            }
            default -> {
                driveTo(mirrorIfRed(3.47, 0.80, -Math.PI * 0.5), 0.16, 0.08);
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
                // If still on Red half / corridor when ENDGAME begins, exit via upper corridor first
                Pose2d cur = chassis.getPoseOf(new Translation2d());
                if ((!isRed && cur.getX() > 5.5) || (isRed && cur.getX() < kFieldLengthM - 5.5)) {
                    vaultLauncherMotor.setThrottle(0.0);
                    driveTo(mirrorIfRed(4.50, 7.30, Math.PI), 0.30, 0.25);
                    return;
                }
                if (driveTo(mirrorIfRed(3.47, 0.80, -Math.PI * 0.5), 0.24, 0.15)) {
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
                // Line up dead-center outside the 1.8 m Plank boarding gate (y = 4.00)
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(5.10, 4.00, 0.0), 0.22, 0.15)) {
                    endgameStep = 2;
                    stepTimerS = 0.0;
                }
            }
            case 2 -> {
                // Drive straight through the gate to the Plank end and press down with plank arm
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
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
            case 3 -> {
                // Board THE PLANK straight along y = 4.00 and hold symmetrical balance with Cannoneer
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(7.37, 4.00, 0.0), 0.14, 0.10)) {
                    holdStopped();
                    stepTimerS += 0.02;
                    if (stepTimerS >= 12.0) {
                        endgameStep = 4;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 4 -> {
                // Collect unlocked Blue Diamond Doubloon at (8.27, 2.81)
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                intakeMotor.setThrottle(0.95);
                if (driveTo(mirrorIfRed(8.27, 2.81, -Math.PI * 0.5), 0.22, 0.15)) {
                    stepTimerS += 0.02;
                    if (stepTimerS >= 1.2) {
                        endgameStep = 5;
                        stepTimerS = 0.0;
                    }
                }
            }
            case 5 -> {
                // Exit through West gate back to Blue half
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(5.10, 4.00, Math.PI), 0.25, 0.20)) {
                    endgameStep = 6;
                }
            }
            case 6 -> {
                // Line up at Blue Vault
                intakeMotor.setThrottle(0.0);
                vaultLauncherMotor.setThrottle(0.0);
                plankArmMotor.setThrottle(0.0);
                if (driveTo(mirrorIfRed(3.47, 0.80, -Math.PI * 0.5), 0.16, 0.08)) {
                    endgameStep = 7;
                    stepTimerS = 0.0;
                }
            }
            default -> {
                driveTo(mirrorIfRed(3.47, 0.80, -Math.PI * 0.5), 0.16, 0.08);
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

    @Override
    public void disabledPeriodic() {
        if (autoStep == 0 && teleopStep == 0) {
            syncStartPose();
        }
    }
}
