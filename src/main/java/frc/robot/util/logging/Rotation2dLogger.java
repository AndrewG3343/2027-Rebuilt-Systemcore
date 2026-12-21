package frc.robot.util.logging;

import org.wpilib.epilogue.CustomLoggerFor;
import org.wpilib.epilogue.logging.ClassSpecificLogger;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.math.geometry.Rotation2d;
import frc.robot.util.MiscUtils;

@CustomLoggerFor(Rotation2d.class)
public class Rotation2dLogger extends ClassSpecificLogger<Rotation2d> {
    public Rotation2dLogger() {
        super(Rotation2d.class);
    }

    @Override
    protected void update(TelemetryTable table, Rotation2d object) {
        table.log("Degrees", MiscUtils.roundToPlace(object.getDegrees(), 2));
        table.log("Radians", MiscUtils.roundToPlace(object.getRadians(), 2));
        table.log("Value", object.getRadians());
    }
}
