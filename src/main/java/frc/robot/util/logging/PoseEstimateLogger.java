package frc.robot.util.logging;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.epilogue.CustomLoggerFor;
import org.wpilib.epilogue.logging.ClassSpecificLogger;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.drivers.vision.limelight.PoseEstimate;

@CustomLoggerFor(PoseEstimate.class)
public class PoseEstimateLogger extends ClassSpecificLogger<PoseEstimate> {
    public PoseEstimateLogger() {
        super(PoseEstimate.class);
    }

    @Override
    protected void update(TelemetryTable table, PoseEstimate object) {
        table.log("Pose", object.pose, Pose2d.struct);
        table.log("Timestamp", Seconds.of(object.timestampSeconds));
        table.log("Latency", object.latencyMillis);
        table.log("Tag Count", object.reportedTagCount);
        table.log("Tag Span", object.tagSpanMeters);
        table.log("Avg Dist To Tag", object.avgTagDistanceMeters);
        table.log("Avg Tag Area", object.avgTagAreaPercent);
        table.log("Is MT2", object.isMT2());
    }
}
