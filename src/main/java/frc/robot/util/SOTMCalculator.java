package frc.robot.util;

import static org.wpilib.units.Units.Feet;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Supplier;

import org.wpilib.epilogue.Logged;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.LinearVelocity;
import org.wpilib.units.measure.Time;
import frc.robot.Constants;
import frc.robot.Constants.SOTMConstants;
import frc.robot.ShooterSquared.ShooterTable;

public class SOTMCalculator {

    private SOTMIteration bestIteration = SOTMIteration.empty();

    private final Supplier<Pose2d> robotPose;
    private final Supplier<ChassisVelocities> robotVelocity;
    private final Supplier<Angle> shooterAngle;
    private final Supplier<ShooterTable> table;

    @Logged
    public record SOTMIteration(int iteration, Translation2d relativePos, Time tau, Translation2d virtualTargetPos,
            Translation2d virtualTargetOffset, Translation2d actualTargetEnd, Distance distFromTarget,
            Time tau_prev) {

        public static SOTMIteration empty() {
            return new SOTMIteration(0, Translation2d.ZERO, Seconds.of(0), Translation2d.ZERO,
                    Translation2d.ZERO, Translation2d.ZERO, Meters.of(0), Seconds.of(0));
        }
    }

    public SOTMCalculator(Supplier<Pose2d> robotPose, Supplier<ChassisVelocities> robotVelocity,
            Supplier<Angle> shooterAngle, Supplier<ShooterTable> table) {
        this.robotPose = robotPose;
        this.robotVelocity = robotVelocity;
        this.shooterAngle = shooterAngle;
        this.table = table;
    }

    private LinearVelocity getBallSpeed(AngularVelocity angularSpeed) {
        return MetersPerSecond.of(angularSpeed.in(RadiansPerSecond) * SOTMConstants.SHOOTER_WHEEL_RAD
                * SOTMConstants.SHOOTER_GEAR_RATIO_FINAL
                * SOTMConstants.SHOOTER_OUTPUT_EFFICIENCY);
    }

    private Time calculateTOF(Distance dist, Angle shooterAngle, ShooterTable table) {
        LinearVelocity speed = getBallSpeed(
                RPM.of(new Vector<>(table.getShooterTable().get(dist.in(Feet))).get(1)));
        speed = speed.times(Math.sin(shooterAngle.in(Radians)));
        return dist.div(speed);
    }

    public void update() {
        var iterations = iterativeSolve(robotVelocity.get(), robotPose.get(), shooterAngle.get(), table.get(), 5);
        bestIteration = iterations.stream()
                .reduce((min, item) -> item.distFromTarget.lt(min.distFromTarget) ? item : min)
                .orElse(SOTMIteration.empty());
    }

    public SOTMIteration getCurrentBestSOTMSolution() {
        return bestIteration;
    }

    private List<SOTMIteration> iterativeSolve(ChassisVelocities robotVelocity, Pose2d robotPose, Angle shooterAngle, ShooterTable table,
            int maxIter) {
        final Translation2d goalPose = Constants.getHubPose().toPose2d().getTranslation();
        final List<SOTMIteration> iterations = new ArrayList<>();
        final Translation2d initalRelPos = goalPose.minus(robotPose.getTranslation());
        Translation2d currRelPos = initalRelPos;
        Time prevTOF = null;
        for (int iter = 0; iter < maxIter; iter++) {
            Time tau_prev;
            if (prevTOF != null) {
                tau_prev = prevTOF;
            } else {
                tau_prev = calculateTOF(Meters.of(currRelPos.getNorm()), shooterAngle, table);
            }
            final Translation2d virtualGoalOffset = new Translation2d(
                    -robotVelocity.vx * tau_prev.in(Seconds),
                    -robotVelocity.vy * tau_prev.in(Seconds));
            final Translation2d virtualGoalPos = goalPose.plus(virtualGoalOffset);
            final Translation2d virtualGoalRelPos = virtualGoalPos.minus(robotPose.getTranslation());
            final Time tau = calculateTOF(Meters.of(virtualGoalRelPos.getNorm()), shooterAngle, table);
            final Translation2d actualTrajEnd = virtualGoalPos
                    .plus(new Translation2d(tau.in(Seconds) * robotVelocity.vx,
                            tau.in(Seconds) * robotVelocity.vy));
            final Translation2d actualOffset = actualTrajEnd.minus(goalPose);
            iterations.add(new SOTMIteration(
                    iter + 1,
                    currRelPos,
                    tau,
                    virtualGoalPos,
                    virtualGoalOffset,
                    actualTrajEnd,
                    Meters.of(actualOffset.getNorm()),
                    tau_prev));
            if (prevTOF != null) {
                final double step = tau.minus(prevTOF).abs(Seconds);
                if (step < 0.01)
                    break;
            }

            currRelPos = virtualGoalPos.minus(robotPose.getTranslation());
            prevTOF = tau;
        }

        return iterations;
    }
}
