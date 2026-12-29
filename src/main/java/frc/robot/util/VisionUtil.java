package frc.robot.util;

import java.util.HashMap;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.function.DoubleFunction;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

import com.ctre.phoenix6.SignalLogger;
import org.wpilib.drivers.vision.limelight.IMUMode;
import org.wpilib.drivers.vision.limelight.PoseEstimate;

import frc.robot.subsystems.LimelightCamera;

public class VisionUtil {
    public static HashMap<LimelightCamera, DoubleFunction<Optional<PoseEstimate>>> poseSources = new HashMap<>();
    public static boolean requestingSeed = false;

    public static void registerPoseSource(LimelightCamera ll, DoubleFunction<Optional<PoseEstimate>> source) {
        poseSources.put(ll, source);
        DriverStationErrors.reportWarning("Limelight " + ll + " registered", false);
    }

    public static void seedIMUs(double driveDeg) {
        for (var l : poseSources.keySet()) {
            l.setRobotOrientation(driveDeg);
        }
    }

    public static void setLLIMUModes(IMUMode mode) {
        for (var l : poseSources.keySet()) {
            SignalLogger.writeString("VisionUtil/Limelights/" + l.getName() + "/imumode", mode.name());
            l.setIMUMode(mode);
        }
    }

    public static LimelightCamera[] registeredLimelights() {
        return poseSources.keySet().toArray(LimelightCamera[]::new);
    }

    public static DoubleFunction<Optional<PoseEstimate>> removeSource(LimelightCamera ll) {
        return poseSources.remove(ll);
    }

    public static void clearSources() {
        poseSources.clear();
    }

    public static Optional<PoseEstimate> getPoseFromSource(LimelightCamera ll, double driveYawRad) {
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