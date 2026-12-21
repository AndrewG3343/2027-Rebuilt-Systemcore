package frc.robot.util.logging;

import org.wpilib.epilogue.CustomLoggerFor;
import org.wpilib.epilogue.logging.ClassSpecificLogger;
import org.wpilib.telemetry.TelemetryTable;
import frc.robot.util.MiscUtils;

@CustomLoggerFor(Double.class)
public class DoubleLogger extends ClassSpecificLogger<Double> {
    public DoubleLogger() {
        super(Double.class);
    }

    @Override
    protected void update(TelemetryTable table, Double object) {
        table.log("Value", object);
        table.log("Value Rounded", MiscUtils.roundToPlace(object, 2));
    }
}
