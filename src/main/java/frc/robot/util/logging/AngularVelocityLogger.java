package frc.robot.util.logging;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.wpilib.epilogue.CustomLoggerFor;
import org.wpilib.epilogue.logging.ClassSpecificLogger;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.AngularVelocity;
import frc.robot.util.MiscUtils;

@CustomLoggerFor(AngularVelocity.class)
public class AngularVelocityLogger extends ClassSpecificLogger<AngularVelocity> {

    public AngularVelocityLogger() {
        super(AngularVelocity.class);
    }

    @Override
    protected void update(TelemetryTable table, AngularVelocity object) {
        table.log("RPM", object.in(RPM));
        table.log("RotationsPerSecond", object.in(RotationsPerSecond));
        table.log("RadiansPerSecond", object.in(RadiansPerSecond));
        table.log("RPM (Rounded)", MiscUtils.roundToPlace(object.in(RPM), 1));
        table.log("RotationsPerSecond (Rounded)", MiscUtils.roundToPlace(object.in(RotationsPerSecond), 2));
        table.log("RadiansPerSecond (Rounded)", MiscUtils.roundToPlace(object.in(RadiansPerSecond), 2));
    }
}
