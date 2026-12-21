// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.InfeedConstants;

@Logged
public class Infeed extends SubsystemBase {
    private final TalonFX infeedMotor;
    private final DutyCycleOut vbusControl;
    private final VoltageOut voltageControl;
    private double targetVbus = 0;
    private double targetVoltage = 0;
    private InfeedStates state = InfeedStates.OFF;
    private boolean needsReapply = false;

    private final StatusSignal<Voltage> voltage;
    private final StatusSignal<Current> current;
    private final StatusSignal<Temperature> temp;

    public enum InfeedStates {
        INFEED_VBUS, INFEED_VOLTAGE, OFF
    }

    /** Creates a new Infeed. */
    public Infeed() {
        infeedMotor = new TalonFX(InfeedConstants.CAN_ID, InfeedConstants.BUS);

        voltageControl = new VoltageOut(0).withEnableFOC(false);
        vbusControl = new DutyCycleOut(0).withEnableFOC(false);

        infeedMotor.getConfigurator().apply(InfeedConstants.motorConfigs);
        infeedMotor.getConfigurator().apply(InfeedConstants.currConfigsBig);

        voltage = infeedMotor.getMotorVoltage();
        current = infeedMotor.getStatorCurrent();
        temp = infeedMotor.getDeviceTemp();

        BaseStatusSignal.setUpdateFrequencyForAll(10, voltage, current, temp);

        infeedMotor.optimizeBusUtilization();
    }

    public Command runVbusCommand(double vbus) {
        return runOnce(() -> {
            targetVbus = vbus;
            state = vbus == 0 ? InfeedStates.OFF : InfeedStates.INFEED_VBUS;
            needsReapply = true;
        
        });
    }

    public Command runVoltageCommand(double volts) {
        return runOnce(() -> {
            targetVoltage = volts;
            state = volts == 0 ? InfeedStates.OFF : InfeedStates.INFEED_VOLTAGE;
            needsReapply = true;
        });
    }

    public void resetTele() {
        state = InfeedStates.OFF;
        targetVbus = 0;
        needsReapply = true;
    }

    @Override
    public void periodic() {

        // Robot.batteryLogger.reportUsage("Infeed", infeedMotor.getSupplyCurrent().getValueAsDouble());

        // This method will be called once per scheduler run
        if (needsReapply) {
            needsReapply = false;
            switch (state) {
                case INFEED_VBUS:
                    infeedMotor.setControl(vbusControl.withOutput(targetVbus));
                    break;
                case INFEED_VOLTAGE:
                    infeedMotor.setControl(voltageControl.withOutput(targetVoltage));
                    break;
                case OFF:
                    infeedMotor.setControl(vbusControl.withOutput(0));
                    break;
            }
        }

        BaseStatusSignal.refreshAll(current, voltage, temp);
    }

    @Override
    public void simulationPeriodic() {

    }
}
