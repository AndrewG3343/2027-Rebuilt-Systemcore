package frc.robot.subsystems;

import java.util.Arrays;
import java.util.Optional;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.kinematics.ChassisVelocities;

import org.wpilib.drivers.vision.limelight.IMUMode;
import org.wpilib.drivers.vision.limelight.Limelight;
import org.wpilib.drivers.vision.limelight.PoseEstimate;
import org.wpilib.drivers.vision.limelight.PoseEstimateType;

import frc.robot.util.MiscUtils;
import frc.robot.util.VisionUtil;

public class LimelightCamera extends Limelight {

    private Transform3d robotToCamera;
    private boolean trustSingleTag = true;
    public static final Field field = Fields.FRC_2026_REBUILT_WELDED.loadField();

    public LimelightCamera(String name, Optional<Integer[]> tagFilter) {
        super(name);
        if (tagFilter.isPresent()) {
            var tagNums = field.getTags().stream().map(at -> at.getID());
            var tags = Arrays.asList(tagFilter.get());
            setFiducialIdFiltersOverride(tagNums.filter(t -> !tags.contains(t)).mapToInt(Integer::intValue).toArray());
        }

        robotToCamera = new Transform3d(Pose3d.ZERO, getLatestResults().cameraPoseRobotSpace);

        setIMUMode(IMUMode.INTERNAL_EXTERNAL_ASSIST);
        setRewindEnabled(true);
        new Thread(() -> {
            while (robotToCamera.equals(Transform3d.ZERO)) {
                System.out.println(getName() + " is looking for robotToCamera transform...");
                robotToCamera = new Transform3d(Pose3d.ZERO,
                        getLatestResults().cameraPoseRobotSpace);
                try {
                    Thread.sleep(1000);
                } catch (InterruptedException ignored) {
                }
            }
            System.out.println(getName() + " found robotToCamera transform");
        }).start();

        VisionUtil.registerPoseSource(this, this::getMT2);
    }

    public void setTrustSingleTag(boolean trustSingleTag) {
        this.trustSingleTag = trustSingleTag;
    }

    public boolean trustPose(ChassisVelocities chassisSpeeds, Rotation2d chassisRot) {
        var latest = getLatestResults();

        return latest.valid
                && (Math.abs(MiscUtils.modWrapNegative(latest.imu.robotYawDegrees, 360)
                        - MiscUtils.modWrapNegative(chassisRot.getDegrees(), 360)) <= 5)
                && ((Math.abs(chassisSpeeds.omega) <= 1 &&
                        trustSingleTag)
                        || latest.getTargetCount() > 1);
    }

    public Optional<PoseEstimate> getMT2(double driveYawRad) {
        var vRes = getPoseEstimate(PoseEstimateType.MT2_WPIBLUE);
        if (vRes == null || vRes.rawFiducials == null || vRes.rawFiducials.length == 0)
            return Optional.empty();
        if (vRes.pose.getTranslation().getNorm() == 0.0)
            return Optional.empty();
        if (!trustSingleTag && vRes.reportedTagCount < 2)
            return Optional.empty();
        if (!getLatestResults().valid) {
            return Optional.empty();
        }

        return Optional.of(vRes);
    }

    public Transform3d getRobotToCamera() {
        return robotToCamera;
    }

    @Override
    public String toString() {
        return String.format("Limelight(name: %s, transform: %s)", getName(), robotToCamera);
    }

    @Override
    public boolean equals(Object obj) {
        if (obj instanceof LimelightCamera ll) {
            return getName().equals(ll.getName());
        }
        return false;
    }

    @Override
    public int hashCode() {
        return 17 * 31 + getName().hashCode();
    }
}
