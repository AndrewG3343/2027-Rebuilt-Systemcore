// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Rotations;

import java.util.List;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import org.wpilib.epilogue.Logged;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants;

@Logged
public class ShooterHood extends SubsystemBase {
    private final TalonFX pivotMotor = new TalonFX(Constants.ShooterConstants.HOOD_CAN_ID,
            Constants.ShooterConstants.PIVOT_BUS);
    private final StatusSignal<Angle> position = pivotMotor.getPosition();
    private final StatusSignal<Current> current = pivotMotor.getStatorCurrent();
    private final StatusSignal<Voltage> voltage = pivotMotor.getMotorVoltage();
    private final StatusSignal<Temperature> temp = pivotMotor.getDeviceTemp();
    private Angle targetPivotPosition = Radians.of(0);
    private double targetPivotVbus = 0;
    private final PositionVoltage pidControl = new PositionVoltage(targetPivotPosition);
    private final DutyCycleOut vbusControl = new DutyCycleOut(0);
    private final DutyCycleOut zeroVbusControl = new DutyCycleOut(0).withIgnoreSoftwareLimits(true);
    private final double ZERO_VBUS = -0.25;
    private final double ZERO_THRESH_AMPS = 60;
    private boolean needsReapply = false;

    public enum PivotState {
        OFF,
        VBUS,
        RUN_DOWN,
        POSITION
    }

    private PivotState pivotState = PivotState.OFF;

    /** Creates a new ShooterHood. */
    public ShooterHood() {
        pivotMotor.getConfigurator().apply(Constants.ShooterConstants.pivotOutputConfigs);
        pivotMotor.getConfigurator().apply(Constants.ShooterConstants.pivotBounds);
        pivotMotor.getConfigurator().apply(Constants.ShooterConstants.pivotCurrentLimits);
        Constants.ShooterConstants.pidConstantsPivot.apply(pivotMotor, List.of(Slot0Configs.class));

        BaseStatusSignal.setUpdateFrequencyForAll(10, temp, current);
        BaseStatusSignal.setUpdateFrequencyForAll(100, voltage, position);

        pivotMotor.optimizeBusUtilization();

    }

    public void setHoodToZero() {
        pivotMotor.setPosition(0);
    }

    public Angle getAngle() {
        var slope = (Constants.ShooterConstants.PIVOT_ANGLE_RANGE[1] - Constants.ShooterConstants.PIVOT_ANGLE_RANGE[0])
                / (Constants.ShooterConstants.PIVOT_ROT_RANGE[1] - Constants.ShooterConstants.PIVOT_ROT_RANGE[0]);
        return Degrees.of(Constants.ShooterConstants.PIVOT_ANGLE_RANGE[0]
                + pivotMotor.getPosition(true).getValue().in(Rotations) * slope);
    }

    public Command zeroCommand() {
        return vbusZero(ZERO_VBUS).andThen(Commands.waitUntil(() -> current.getValueAsDouble() > ZERO_THRESH_AMPS))
                .andThen(vbusZero(0).alongWith(Commands.runOnce(() -> pivotMotor.setPosition(0))));
    }

    public Command runDownCommand() {
        return runOnce(() -> {
            pivotState = PivotState.RUN_DOWN;
            needsReapply = true;
        });
    }

    public Command buttonRunDownCommand() {
        return runOnce(() -> {
            pivotState = PivotState.RUN_DOWN;
            needsReapply = true;
        });
    }

    public void runDown() {
        pivotState = PivotState.RUN_DOWN;
        needsReapply = true;
    }

    public Command vbusZero(double vbus) {
        return Commands.runOnce(() -> pivotMotor.setControl(zeroVbusControl.withOutput(vbus)));
    }

    public Command runPivotOpenLoopCommand(double vbus) {
        return Commands.runOnce(() -> {
            targetPivotVbus = vbus;
            pivotState = vbus == 0 ? PivotState.OFF : PivotState.VBUS;
            needsReapply = true;
        });
    }

    public Command runPivotToPositionCommand(Angle position) {
        return Commands.runOnce(() -> runPivotToPosition(position));
    }

    public void runPivotToPosition(Angle position) {
        targetPivotPosition = position;
        pivotState = PivotState.POSITION;
        needsReapply = true;
    }

    @Override
    public void periodic() {

        if (needsReapply) {
            needsReapply = false;
            switch (pivotState) {
                case OFF:
                    pivotMotor.setControl(vbusControl.withOutput(0));
                    break;
                case VBUS:
                    pivotMotor.setControl(vbusControl.withOutput(targetPivotVbus));
                    break;
                case RUN_DOWN:
                    pivotMotor.setControl(zeroVbusControl.withOutput(ZERO_VBUS));
                    if (current.getValueAsDouble() > ZERO_THRESH_AMPS) {
                        targetPivotVbus = 0;
                        pivotState = PivotState.OFF;
                    }
                    needsReapply = true;
                    break;
                case POSITION:
                    pivotMotor.setControl(pidControl.withPosition(targetPivotPosition));
                    break;
            }
        }
        BaseStatusSignal.refreshAll(voltage, current, temp, position);
    }
}
