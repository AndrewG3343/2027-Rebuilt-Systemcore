package frc.robot.subsystems;

import java.util.Arrays;
import java.util.Optional;

import org.wpilib.epilogue.Logged;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.ChassisVelocities;
import frc.robot.util.MiscUtils;
import frc.robot.util.VisionUtil;
import com.limelightvision.IMUMode;
import com.limelightvision.LimelightResults;
import com.limelightvision.PoseEstimate;
import com.limelightvision.PoseEstimateType;
import com.limelightvision.Limelight;
@Logged
public class Limelightcamera {
    private final Limelight ll;
    private final String name;
    Optional<Integer[]> tagFilter;
    private Transform3d robotToCamera;
    private boolean trustSingleTag = true;
    public static final Field field = Fields.FRC_2026_REBUILT_WELDED.loadField();

    public Limelightcamera(String name, Optional<Integer[]> tagFilter) {
        this.name = name;
        this.tagFilter = tagFilter;
        ll = new Limelight(name);

        if (tagFilter.isPresent()) {
            var tagNums = field.getTags().stream().map(at -> at.getID());
            var tags = Arrays.asList(tagFilter.get());
            ll.setFiducialIdFiltersOverride(tagNums.filter(t -> !tags.contains(t)).mapToInt(Integer::intValue).toArray());
        }

        robotToCamera = new Transform3d(Pose3d.ZERO, ll.getLatestResults().cameraPoseRobotSpace);

      ll.setIMUMode(IMUMode.INTERNAL_EXTERNAL_ASSIST);
        ll.setRewindEnabled( true);

        new Thread(() -> {
            while (robotToCamera.equals(Transform3d.ZERO)) {
                System.out.println(name + " is looking for robotToCamera transform...");
                robotToCamera = new Transform3d(Pose3d.ZERO,
                        ll.getLatestResults().cameraPoseRobotSpace);
                try {
                    Thread.sleep(20);
                } catch (InterruptedException ignored) {
                }
            }
            System.out.println(name + " found robotToCamera transform");
        }).start();

        VisionUtil.registerPoseSource(this, this::getMT2);
    }

    public void setTrustSingleTag(boolean trustSingleTag) {
        this.trustSingleTag = trustSingleTag;
    }

    public void setIMUMode(boolean on) {
        ll.setIMUMode(on ? IMUMode.INTERNAL_EXTERNAL_ASSIST : IMUMode.EXTERNAL);
    }

    public boolean trustPose(ChassisVelocities chassisSpeeds, Rotation2d chassisRot) {
        return getTV()
                && (Math.abs(MiscUtils.modWrapNegative(getLimelightRobotYaw(), 360)
                        - MiscUtils.modWrapNegative(chassisRot.getDegrees(), 360)) <= 5)
                && ((/*
                      * Math.sqrt(
                      * chassisSpeeds.
                      * vxMetersPerSecond *
                      * chassisSpeeds.
                      * vxMetersPerSecond
                      * + chassisSpeeds.
                      * vyMetersPerSecond *
                      * chassisSpeeds.
                      * vyMetersPerSecond) <=
                      * 1
                      */ Math.abs(chassisSpeeds.omega) <= 1 &&
                        trustSingleTag)
                        || getTagCount() > 1);
    }

    public double getTX(boolean nc) {
        return nc ? ll.getLatestResults().txDegreesNoCrosshair : ll.getLatestResults().txDegrees;
    }

    public double getTY(boolean nc) {
        return nc ? ll.getLatestResults().tyDegreesNoCrosshair : ll.getLatestResults().tyDegrees;
    }

    public void saveReplay(double seconds) {
        ll.triggerRewindCapture(seconds);
    }

    public double getTA() {
        return ll.getLatestResults().targetAreaPercent;
    }

    public boolean getTV() {
        return ll.getLatestResults().valid;
    }

    public int getTagCount() {
        return ll.getLatestResults().getTargetCount();
    }

    public PoseEstimate getRawMT2() {
        return ll.getPoseEstimate(PoseEstimateType.MT2_WPIBLUE);
    }

    public Optional<PoseEstimate> getMT2(double driveYawRad) {
        var vRes = ll.getPoseEstimate(PoseEstimateType.MT2_WPIBLUE);
        if (vRes.pose.getTranslation().getNorm() == 0.0)
            return Optional.empty();
        if (vRes == null || vRes.rawFiducials == null || vRes.rawFiducials.length < 1) {
            return Optional.empty();
        }
        // if (vRes.rawFiducials[0].distToCamera > 3) {
        // return new PoseEstimate(); // too far away
        // }

        if (!trustSingleTag && vRes.reportedTagCount < 2) {
            return Optional.empty();
        }
        if (/* vRes.tagCount < 2 || */!getTV()) {
            return Optional.empty();
        }

        return Optional.of(vRes);

        // int tagID = vRes.rawFiducials[0].id;
        // double tync = vRes.rawFiducials[0].tync;
        // double txnc = vRes.rawFiducials[0].txnc;
        // Pose2d tagPose2d = field.getTagPose(tagID).get().toPose2d();
        // Translation2d camToTagTranslation = new Pose3d(Translation3d.kZero,
        // new Rotation3d(0, Units.degreesToRadians(-tync),
        // Units.degreesToRadians(txnc)))
        // .transformBy(
        // new Transform3d(new Translation3d(vRes.rawFiducials[0].distToCamera, 0, 0),
        // Rotation3d.kZero))
        // .getTranslation().rotateBy(new Rotation3d(0,
        // getRobotToCamera().getRotation().getY(), 0))
        // .toTranslation2d();
        // double camToTagRotation = driveYawRad -
        // getRobotToCamera().getRotation().getZ()
        // + camToTagTranslation.getAngle().getRadians();
        // Translation2d fieldToCameraTranslation = new
        // Pose2d(tagPose2d.getTranslation(),
        // Rotation2d.fromRadians(camToTagRotation + Math.PI))
        // .transformBy(new Transform2d(camToTagTranslation.getNorm(), 0,
        // Rotation2d.kZero)).getTranslation();
        // Pose2d robotPose = new Pose2d(fieldToCameraTranslation,
        // Rotation2d.fromRadians(driveYawRad -
        // getRobotToCamera().getRotation().getZ()))
        // .transformBy(new Transform2d(new Pose2d(getRobotToCamera().getX(),
        // -getRobotToCamera().getY(),
        // getRobotToCamera().getRotation().toRotation2d().times(-1)), Pose2d.kZero));
        // return new PoseEstimate(new Pose2d(robotPose.getTranslation(),
        // Rotation2d.fromRadians(driveYawRad)),
        // vRes.timestampSeconds, vRes.latency, vRes.tagCount, vRes.tagSpan,
        // vRes.avgTagDist, vRes.avgTagArea,
        // vRes.rawFiducials, vRes.isMegaTag2);
    }

    public void seedSolverYaw(double yaw) {
       ll.setRobotOrientation(yaw);
    }
    public String getName() {
        return name;
    }

    public Transform3d getRobotToCamera() {
        return robotToCamera;
    }

    // public int getIMUMode() {
    //     return LimelightHelpers.getIMUMode(name);
    // }

    public double getLimelightRobotYaw() {
        return ll.getLatestResults().imu.robotYawDegrees;
    }

    @Override
    public String toString() {
        return String.format("Limelight(name: %s, transform: %s)", name, robotToCamera);
    }

    @Override
    public boolean equals(Object obj) {
        if (obj instanceof Limelightcamera ll) {
            return name == ll.name;
        }

        return false;
    }

    @Override
    public int hashCode() {
        return 17 * 31 + name.hashCode();
    }
}
