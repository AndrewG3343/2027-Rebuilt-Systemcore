package frc.robot.util.logging;

import static org.wpilib.units.Units.Feet;
import static org.wpilib.units.Units.Meters;

import org.wpilib.epilogue.CustomLoggerFor;
import org.wpilib.epilogue.logging.ClassSpecificLogger;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.Distance;
import frc.robot.util.MiscUtils;

@CustomLoggerFor(Distance.class)
public class DistanceLogger extends ClassSpecificLogger<Distance> {
    public DistanceLogger() {
        super(Distance.class);
    }

    @Override
    protected void update(TelemetryTable table, Distance object) {
        table.log("Feet", MiscUtils.roundToPlace(object.in(Feet), 2));
        table.log("Meters", MiscUtils.roundToPlace(object.in(Meters), 2));
    }
}
