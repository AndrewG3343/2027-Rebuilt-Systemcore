package frc.robot.util;

import java.util.HashMap;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.DoubleFunction;

import com.ctre.phoenix6.SignalLogger;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc.robot.subsystems.Limelightcamera;
import com.limelightvision.PoseEstimate;

public class VisionUtil {
    public static HashMap<Limelightcamera, DoubleFunction<Optional<PoseEstimate>>> poseSources = new HashMap<>();
    public static boolean requestingSeed = false;

    public static void registerPoseSource(Limelightcamera ll, DoubleFunction<Optional<PoseEstimate>> source) {
        poseSources.put(ll, source);
        DriverStationErrors.reportWarning("Limelight " + ll + " registered", false);
    }

    public static void seedIMUs(double driveDeg) {
        for (var l : poseSources.keySet()) {
            l.seedSolverYaw(driveDeg);
        }
    }

    public static void setLLIMUModes(boolean on) {
        for (var l : poseSources.keySet()) {
            SignalLogger.writeInteger("VisionUtil/Limelights/" + l.getName() + "/imumode", on ? 4 : 1);
            l.setIMUMode(on);
        }
    }

    public static Limelightcamera[] registeredLimelights() {
        return poseSources.keySet().toArray(Limelightcamera[]::new);
    }

    public static DoubleFunction<Optional<PoseEstimate>> removeSource(Limelightcamera ll) {
        return poseSources.remove(ll);
    }

    public static void clearSources() {
        poseSources.clear();
    }

    public static Optional<PoseEstimate> getPoseFromSource(Limelightcamera ll, double driveYawRad) {
        return poseSources.get(ll).apply(driveYawRad);
    }

    public static void addMeasurements(Consumer<Optional<PoseEstimate>> poseAdder, ChassisVelocities speeds,
            Rotation2d rotation) {
        for (var poseSource : poseSources.entrySet()) {
            var trustIt = poseSource.getKey().trustPose(speeds, rotation);
            SignalLogger.writeBoolean("VisionUtil/Limelights/" + poseSource.getKey().getName() + "/TrustPose", trustIt);
            if (trustIt) {
                poseAdder.accept(poseSource.getValue().apply(rotation.getRadians()));
            }
        }
    }

    public static Command addMeasurementsCommand(Consumer<Optional<PoseEstimate>> poseAddr,
            ChassisVelocities speeds, Rotation2d rot) {
        return Commands.runOnce(() -> addMeasurements(poseAddr, speeds, rot));
    }

    public static void logRequestingSeed() {
        SignalLogger.writeBoolean("VisionUtil/requestingSeed", requestingSeed);
    }
}