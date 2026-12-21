package frc.robot.util.logging;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotations;

import org.wpilib.epilogue.CustomLoggerFor;
import org.wpilib.epilogue.logging.ClassSpecificLogger;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Angle;
import frc.robot.util.MiscUtils;

@CustomLoggerFor(Angle.class)
public class AngleLogger extends ClassSpecificLogger<Angle> {
    public AngleLogger() {
        super(Angle.class);
    }

    @Override
    protected void update(TelemetryTable table, Angle object) {
        table.log("Degrees", MiscUtils.roundToPlace(object.in(Degrees), 2));
        table.log("Radians", MiscUtils.roundToPlace(object.in(Radians), 2));
        table.log("Rotations", MiscUtils.roundToPlace(object.in(Rotations), 2));
    }
}
