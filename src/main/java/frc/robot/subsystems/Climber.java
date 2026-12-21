// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;

import frc.robot.Constants;
import frc.robot.Constants.ClimberConstants;

@Logged
public class Climber extends SubsystemBase {
    private TalonFX climberMotor;
    private DutyCycleOut vbusControl;
    private VoltageOut voltageControl;
    private PositionVoltage pidControl;
    private double targetVoltage = 0;
    private double targetVbus = 0;
    private double targetPosition = 0;
    private final StatusSignal<Angle> position = climberMotor.getPosition();
    private final StatusSignal<Current> current = climberMotor.getStatorCurrent();
    private final StatusSignal<Voltage> voltage = climberMotor.getMotorVoltage();
    private final StatusSignal<Temperature> temp = climberMotor.getDeviceTemp();
    private boolean needsReapply = false;

    public enum ClimberStates {
        CLIMBING_VBUS, CLIMBING_VOLTAGE, CLIMBING_TO_POSITION, OFF
    }

    private ClimberStates state;

    public Climber() {
        state = ClimberStates.OFF;
        climberMotor = new TalonFX(ClimberConstants.CAN_ID, Constants.kCANBus0);
        climberMotor.getConfigurator().apply(ClimberConstants.pidConstants.makeSlot0Configs());
        climberMotor.getConfigurator().apply(ClimberConstants.pidConstants.makeMMConfigs());
        vbusControl = new DutyCycleOut(0);
        voltageControl = new VoltageOut(0);
        pidControl = new PositionVoltage(0);

        BaseStatusSignal.setUpdateFrequencyForAll(10, temp, current);
        BaseStatusSignal.setUpdateFrequencyForAll(100, position, voltage);

        climberMotor.optimizeBusUtilization();

    }

    public Command runVbusCommand(double vbus) {
        return runOnce(() -> {
            targetVbus = vbus;
            state = ClimberStates.CLIMBING_VBUS;
            needsReapply = true;
        });
    }

    public Command runVoltageCommand(double volts) {
        return runOnce(() -> {
            targetVoltage = volts;
            state = ClimberStates.CLIMBING_VOLTAGE;
            needsReapply = true;
        });
    }

    public Command runToPositionCommand(double position) {
        return runOnce(() -> {
            targetPosition = position;
            state = ClimberStates.CLIMBING_TO_POSITION;
            needsReapply = true;
        });
    }

    @Override
    public void periodic() {
        if (needsReapply) {
            needsReapply = false;
            switch (state) {
                case CLIMBING_TO_POSITION:
                    climberMotor.setControl(pidControl
                            .withPosition((targetPosition / (2 * Math.PI)) * ClimberConstants.CLIMBER_GEAR_RATIO));
                    break;
                case CLIMBING_VBUS:
                    climberMotor.setControl(vbusControl.withOutput(targetVbus));
                    break;
                case CLIMBING_VOLTAGE:
                    climberMotor.setControl(voltageControl.withOutput(targetVoltage));
                    break;
                case OFF:
                    climberMotor.setControl(vbusControl.withOutput(0));
                    break;

            }
        }
        BaseStatusSignal.refreshAll(voltage, current, temp, position);
    }

    @Override
    public void simulationPeriodic() {

    }
}