package frc.robot.util.logging;

import com.ctre.phoenix6.hardware.TalonFX;

import org.wpilib.epilogue.CustomLoggerFor;
import org.wpilib.epilogue.logging.ClassSpecificLogger;
import org.wpilib.telemetry.TelemetryTable;
import frc.robot.util.MiscUtils;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Volts;

@CustomLoggerFor(TalonFX.class)
public class TalonFXLogger extends ClassSpecificLogger<TalonFX> {
    public TalonFXLogger() {
        super(TalonFX.class);
    }

    @Override
    protected void update(TelemetryTable table, TalonFX object) {
        table.log("Position (Rotations)", MiscUtils.roundToPlace(object.getPosition(false).getValue().in(Rotations), 2));
        table.log("Velocity (RPM)", object.getVelocity(false).getValue().in(RPM));
        table.log("Acceleration (RPS^2)", object.getAcceleration(false).getValue().in(RotationsPerSecondPerSecond));
        table.log("Stator Current (A)", object.getStatorCurrent(false).getValue().in(Amps));
        table.log("Motor Voltage (Volts)", object.getMotorVoltage(false).getValue().in(Volts));
        table.log("Motor Temp (°C)", object.getDeviceTemp(false).getValue().in(Celsius));
    }
}
