package frc.robot.util;

import static org.wpilib.units.Units.MetersPerSecondPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;

import java.util.Optional;

import org.wpilib.epilogue.Logged;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.LinearAcceleration;
import frc.robot.Constants;
import frc.robot.ShooterSquared;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class SOTMBetterThanGabe extends SudoSubsystem {
        double tof;
        double driftX;
        double driftY;
        public ShooterSquared shooter;
        CommandSwerveDrivetrain drivetrain = TunerConstants.getDrivetrain();

        ChassisVelocities robotSpeed;
        private AngularVelocity initialBallVelocity;
        private AngularVelocity initialBallVelocityY = RadiansPerSecond.of(0);
        private AngularVelocity initialBallVelocityX = RadiansPerSecond.of(0);
        Pose2d robotPose;
        public Optional<Pose2d> movingHubPose = Optional.empty();

        public SOTMBetterThanGabe(ShooterSquared shooterSquared) {
                shooter = shooterSquared;

        }

        @Logged
        public double getTof() {
                LinearAcceleration gravity = MetersPerSecondPerSecond.of(-9.81);
                double underRoot = (initialBallVelocityY.times(initialBallVelocityY)).magnitude()
                                + (gravity.magnitude() * 2 * Constants.SOTMConstants.SHOOTER_TO_TARGET);
                if (underRoot < 0)
                        return 0;

                double tof = (initialBallVelocityY.magnitude()
                                + Math.sqrt((initialBallVelocityY.times(initialBallVelocityY)).magnitude()
                                                + (gravity.magnitude() * 2
                                                                * Constants.SOTMConstants.SHOOTER_TO_TARGET)))
                                / -gravity.magnitude();
                return tof;
        }

        private double getDriftX() {
                double driftX = robotSpeed.vx * tof;
                return driftX;
        }

        private double getDriftY() {
                double driftY = robotSpeed.vy * tof;
                return driftY;
        }

        private Optional<Pose2d> transformedHub() {
                boolean possibleShot = tof > 0;
                Pose2d newHubPose;
                double targetX;
                double targetY;

                if (possibleShot) {
                        targetX = Constants.getHubPose().toPose2d().getX() - driftX;
                        targetY = Constants.getHubPose().toPose2d().getY() - driftY;

                        Rotation2d aimAngle = new Rotation2d(
                                        robotPose.getX() - targetX,
                                        robotPose.getY() - targetY);

                        newHubPose = new Pose2d(targetX,
                                        targetY, aimAngle);
                } else {
                        return Optional.empty();
                }
                return Optional.of(newHubPose);
        }

        public Rotation2d getRegularHubAngle() {
                Pose2d currentPose = drivetrain.getPose2d();
                Pose2d hubPose = Constants.getHubPose().toPose2d();

                return currentPose.getTranslation()
                                .minus(hubPose.getTranslation())
                                .getAngle().orElse(Rotation2d.ZERO);
        }

        public void update() {
                double distanceFromHub = drivetrain.getDistFromHub();
                double shooterAngle = shooter.getShooterTableAngle(distanceFromHub,
                                () -> shooter.getCurrentShooterTable());
                initialBallVelocity = RadiansPerSecond
                                .of(shooter.getShooter(false).getVelocityFinal()
                                                .times(Constants.SOTMConstants.SHOOTER_WHEEL_RAD).magnitude());
                initialBallVelocityY = RadiansPerSecond
                                .of(initialBallVelocity.times(Math.sin(shooterAngle))
                                                .magnitude());

                initialBallVelocityX = RadiansPerSecond
                                .of(initialBallVelocity.times(Math.cos(shooter.getShooterAngle().magnitude()))
                                                .magnitude());
                robotPose = drivetrain.getPose2d();

                robotSpeed = drivetrain.getSpeeds();

                tof = getTof();
                driftX = getDriftX();
                driftY = getDriftY();
                movingHubPose = transformedHub();

        }

        @Override
        public void periodic() {

        }

        @Override
        public void robotPeriodic() {

        }

}