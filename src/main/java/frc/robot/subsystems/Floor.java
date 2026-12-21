// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static org.wpilib.units.Units.RotationsPerSecond;

import java.util.function.BooleanSupplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;

import org.wpilib.epilogue.Logged;
import org.wpilib.epilogue.NotLogged;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import frc.robot.Constants.PoofsConstants;

@Logged
public class Floor extends SubsystemBase {
    private final TalonFX floorMotor;
    private final TalonFX starMotor;
    private final TalonFX funnelMotorRight;
    private final TalonFX funnelMotorLeft;

    private final DutyCycleOut vbusControl;
    private final VoltageOut voltageControl;
    // private final Follower rightFollow;

    private double targetFloorVbus = 0;
    private double targetFloorVoltage = 0;
    private double targetStarVbus = 0;
    private double targetStarVoltage = 0;
    private double targetLeftFunnelVbus = 0;
    private double targetRightFunnelVbus = 0;
    private double targetFunnelVoltage = 0;
    private boolean needsReapply = false;

    private final StatusSignal<Voltage> voltageFloor, voltageStar, voltageFunnelL, voltageFunnelR;
    private final StatusSignal<Current> currentFloor, currentStar, currentFunnelL, currentFunnelR;
    private final StatusSignal<Temperature> tempFloor, tempStar, tempFunnelL, tempFunnelR;
    private final StatusSignal<AngularVelocity> velocityFunnelL, velocityFunnelR, velocityStar;

    private PoofsState state = PoofsState.OFF;

    public enum PoofsState {
        RUN_VBUS, RUN_VOLTAGE, OFF
    }

    public static final double math(double a) {
        return Math.floor(a);
    }

    public Floor() {
        floorMotor = new TalonFX(PoofsConstants.FLOOR_CAN_ID, PoofsConstants.ROLLER_BUS);
        starMotor = new TalonFX(PoofsConstants.STAR_CAN_ID, PoofsConstants.STAR_BUS);
        funnelMotorLeft = new TalonFX(PoofsConstants.FUNNEL_CAN_ID_LEFT, PoofsConstants.FUNNEL_BUS_LEFT);
        funnelMotorRight = new TalonFX(PoofsConstants.FUNNEL_CAN_ID_RIGHT, PoofsConstants.FUNNEL_BUS_RIGHT);

        voltageControl = new VoltageOut(0);
        vbusControl = new DutyCycleOut(0);
        // rightFollow = new Follower(PoofsConstants.FUNNEL_CAN_ID_LEFT, PoofsConstants.funnelsAlignment);

        floorMotor.getConfigurator().apply(PoofsConstants.floorConfigs);
        starMotor.getConfigurator().apply(PoofsConstants.starConfigs);
        funnelMotorLeft.getConfigurator().apply(PoofsConstants.funnelConfigsLeft);
        funnelMotorRight.getConfigurator().apply(PoofsConstants.funnelConfigsRight);
        floorMotor.getConfigurator().apply(PoofsConstants.floorCurrLimits);
        starMotor.getConfigurator().apply(PoofsConstants.starCurrLimits);
        funnelMotorLeft.getConfigurator().apply(PoofsConstants.funnelCurrLimitsLeft);
        funnelMotorRight.getConfigurator().apply(PoofsConstants.funnelCurrLimitsRight);
        floorMotor.getConfigurator().apply(PoofsConstants.floorRampConfigs);
        // funnelMotorLeft.getConfigurator().apply(PoofsConstants.floorRampConfigs);
        // funnelMotorRight.getConfigurator().apply(PoofsConstants.floorRampConfigs);
        // starMotor.getConfigurator().apply(PoofsConstants.floorRampConfigs);

        voltageFloor = floorMotor.getMotorVoltage();
        currentFloor = floorMotor.getStatorCurrent();
        tempFloor = floorMotor.getDeviceTemp();
        voltageStar = starMotor.getMotorVoltage();
        currentStar = starMotor.getStatorCurrent();
        tempStar = starMotor.getDeviceTemp();
        voltageFunnelL = funnelMotorLeft.getMotorVoltage();
        currentFunnelL = funnelMotorLeft.getStatorCurrent();
        tempFunnelL = funnelMotorLeft.getDeviceTemp();
        velocityFunnelL = funnelMotorLeft.getVelocity();
        voltageFunnelR = funnelMotorRight.getMotorVoltage();
        currentFunnelR = funnelMotorRight.getStatorCurrent();
        tempFunnelR = funnelMotorRight.getDeviceTemp();
        velocityFunnelR = funnelMotorRight.getVelocity();
        velocityStar = starMotor.getVelocity();

        BaseStatusSignal.setUpdateFrequencyForAll(50, currentStar, velocityFunnelL, velocityFunnelR, velocityStar,
                funnelMotorLeft.getDutyCycle());

        BaseStatusSignal.setUpdateFrequencyForAll(10, voltageFloor, voltageStar, voltageFunnelL, voltageFunnelR,
                currentFloor,
                currentFunnelL, currentFunnelR, tempFloor, tempStar, tempFunnelL, tempFunnelR);

        ParentDevice.optimizeBusUtilizationForAll(floorMotor, starMotor, funnelMotorLeft, funnelMotorRight);
    }

    public BooleanSupplier isJammed() {
        return () -> ((currentFunnelL.getValueAsDouble() > PoofsConstants.STRAWBERRY_JAM_THRESHOLD
                && (velocityFunnelL.getValue().in(RotationsPerSecond) < 1))
                || (currentFunnelR.getValueAsDouble() > PoofsConstants.STRAWBERRY_JAM_THRESHOLD
                        && velocityFunnelR.getValue().in(RotationsPerSecond) < 1))
                && (state != PoofsState.OFF);
    }

    @NotLogged
    public Command runVbusCommand(double floorVbus, double starVbus, double leftFunnelVbus, double rightFunnelVbus) {
        return runOnce(() -> {
            targetFloorVbus = floorVbus;
            targetStarVbus = starVbus;
            targetLeftFunnelVbus = leftFunnelVbus;
            targetRightFunnelVbus = rightFunnelVbus;
            state = (floorVbus + starVbus + leftFunnelVbus + rightFunnelVbus == 0) ? PoofsState.OFF : PoofsState.RUN_VBUS;
            needsReapply = true;
        });
    }

    public Command runVoltageCommand(double floorVolts, double starVolts, double funnelVolts) {
        return runOnce(() -> {
            targetFloorVoltage = floorVolts;
            targetStarVoltage = starVolts;
            targetFunnelVoltage = funnelVolts;
            state = (floorVolts + starVolts + funnelVolts == 0) ? PoofsState.OFF : PoofsState.RUN_VOLTAGE;
            needsReapply = true;
        });
    }

    public void resetTele() {
        state = PoofsState.OFF;
        targetFloorVbus = 0;
        targetLeftFunnelVbus = 0;
        targetRightFunnelVbus = 0;
        targetStarVbus = 0;
        needsReapply = true;
    }

    public double getLeftFunnelStator() {
        return funnelMotorLeft.getStatorCurrent(true).getValueAsDouble();
    }

    public double getRightFunnelStator() {
        return funnelMotorRight.getStatorCurrent(true).getValueAsDouble();
    }

    public Command truobleFloor(double vbus) {
        return runOnce(() -> funnelMotorLeft.setControl(vbusControl.withOutput(vbus)));
    }

    @Override
    public void periodic() {

        // Robot.batteryLogger.reportUsage("Floor/Floor", floorMotor.getSupplyCurrent().getValueAsDouble());
        // Robot.batteryLogger.reportUsage("Floor/Star", starMotor.getSupplyCurrent().getValueAsDouble());
        // Robot.batteryLogger.reportUsage("Floor/Funnel Left", funnelMotorLeft.getSupplyCurrent().getValueAsDouble());
        // Robot.batteryLogger.reportUsage("Floor/Funnel Right", funnelMotorRight.getSupplyCurrent().getValueAsDouble());

        // This method will be called once per scheduler run
        if (needsReapply) {
            needsReapply = false;
            switch (state) {
                case OFF:
                    floorMotor.setControl(vbusControl.withOutput(targetFloorVbus));
                    starMotor.setControl(vbusControl.withOutput(targetStarVbus));
                    funnelMotorLeft.setControl(vbusControl.withOutput(targetLeftFunnelVbus));
                    funnelMotorRight.setControl(vbusControl.withOutput(targetRightFunnelVbus));
                    break;
                case RUN_VBUS:
                    floorMotor.setControl(vbusControl.withOutput(targetFloorVbus));
                    starMotor.setControl(vbusControl.withOutput(targetStarVbus));
                    funnelMotorLeft.setControl(vbusControl.withOutput(targetLeftFunnelVbus));
                    funnelMotorRight.setControl(vbusControl.withOutput(targetRightFunnelVbus));
                    break;
                case RUN_VOLTAGE:
                    floorMotor.setControl(voltageControl.withOutput(targetFloorVoltage));
                    starMotor.setControl(voltageControl.withOutput(targetStarVoltage));
                    funnelMotorLeft.setControl(voltageControl.withOutput(targetFunnelVoltage));
                    break;

            }
        }

        // these are separated because of the 2 CAN buses - rio and canivore
        BaseStatusSignal.refreshAll(currentFunnelL, currentFunnelR, voltageFunnelL, voltageFunnelR, tempFunnelL,
                tempFunnelR, currentFloor, voltageFloor, tempFloor, velocityStar);
        BaseStatusSignal.refreshAll(currentStar, voltageStar, tempStar);
    }
}
