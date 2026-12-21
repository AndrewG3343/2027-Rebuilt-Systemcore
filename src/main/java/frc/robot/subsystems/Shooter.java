// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Volts;

import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.function.DoubleSupplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.TorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;

import org.wpilib.epilogue.Logged;
import org.wpilib.math.linalg.Vector;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularAcceleration;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.ShooterConstants;
import frc.robot.ShooterSquared.ShooterTable;
import frc.robot.util.PIDStruct;
import frc.robot.util.SysIDUtil;

@Logged
public class Shooter extends SubsystemBase {

    private final TalonFX shooterFinalMotor;
    private final TalonFX shooterKickerMotor;
    private final TalonFX shooterRampMotor;
    private final DutyCycleOut shooterVbusControlFinal;
    private final DutyCycleOut shooterVbusControlKicker;
    private final DutyCycleOut shooterVbusControlRamp;
    private final VoltageOut shooterVoltageControlFinal;
    private final VoltageOut shooterVoltageControlKicker;
    private final VoltageOut shooterVoltageControlRamp;
    private final VelocityVoltage shooterVelocityControlFinal;
    private final VelocityVoltage shooterVelocityControlKicker;
    private final TorqueCurrentFOC currentControlFinal;
    private final TorqueCurrentFOC currentControlKicker;
    private AngularVelocity shooterTargetVelFinal = RPM.of(0);
    private AngularVelocity shooterTargetVelKicker = RPM.of(0);
    private Voltage shooterTargetVoltageFinal = Volts.of(0);
    private Voltage shooterTargetVoltageKicker = Volts.of(0);
    private Current shooterTargetCurrentFinal = Amps.of(0);
    private Current shooterTargetCurrentKicker = Amps.of(0);
    private double shooterTargetVbusFinal = 0;
    private double shooterTargetVbusKicker = 0;
    private double shooterTargetVbusRamp = 0;
    private ShooterStates state = ShooterStates.OFF;
    private final Map<Boolean, Map<Direction, Command>> sysIDCommandsFinal;
    private final Map<Boolean, Map<Direction, Command>> sysIDCommandsKicker;
    private final StatusSignal<Angle> positionFinal, positionKicker;
    private final StatusSignal<AngularVelocity> velocityFinal, velocityKicker, velocityRamp;
    private final StatusSignal<AngularAcceleration> accelFinal, accelKicker;
    private final StatusSignal<Voltage> voltageFinal, voltageKicker, voltageRamp;
    private final StatusSignal<Current> currentFinal, currentKicker, currentRamp;
    private final StatusSignal<Temperature> tempFinal, tempKicker, tempRamp;
    private boolean needsReapply = false;
    private final Command sysIDFinalAuton, sysIDKickerAuton;

    public enum ShooterStates {
        VELOCITY_SHOT, TESTING_SHOT, CURRENT_SHOT, VOLTAGE_SHOT, VBUS_SHOT, OFF
    }

    public enum SHOOTER_TABLE_INDEX {
        ANGLE, VELOCITY
    }

    /** Creates a new Shooter. */
    public Shooter(boolean left) {
        sysIDCommandsFinal = SysIDUtil.generateTests(
                Optional.of(SysIDUtil.defaultConfig((left ? "Left " : "Right ") + "Shooter Final")),
                this::runFinalVoltage,
                this);
        sysIDCommandsKicker = SysIDUtil.generateTests(
                Optional.of(SysIDUtil.defaultConfig((left ? "Left " : "Right ") + "Shooter Kicker")),
                this::runKickerVoltage,
                this);

        sysIDFinalAuton = SysIDUtil.getSysIDAuton(sysIDCommandsFinal, offCommand(), 3, 0.75, 3, 3);
        sysIDKickerAuton = SysIDUtil.getSysIDAuton(sysIDCommandsKicker, offCommand(), 3, 0.75, 3, 3);

        if (left) {
            shooterFinalMotor = new TalonFX(ShooterConstants.LEFT_FINAL_CAN_ID, ShooterConstants.LF_BUS);
            shooterKickerMotor = new TalonFX(ShooterConstants.LEFT_KICKER_CAN_ID, ShooterConstants.LK_BUS);
            shooterRampMotor = new TalonFX(ShooterConstants.LEFT_RAMP_CAN_ID, ShooterConstants.LR_BUS);
        } else {
            shooterFinalMotor = new TalonFX(ShooterConstants.RIGHT_FINAL_CAN_ID, ShooterConstants.RF_BUS);
            shooterKickerMotor = new TalonFX(ShooterConstants.RIGHT_KICKER_CAN_ID, ShooterConstants.RK_BUS);
            shooterRampMotor = new TalonFX(ShooterConstants.RIGHT_RAMP_CAN_ID, ShooterConstants.RR_BUS);
        }

        shooterVbusControlFinal = new DutyCycleOut(0);
        shooterVbusControlKicker = new DutyCycleOut(0);
        shooterVbusControlRamp = new DutyCycleOut(0);
        shooterVoltageControlFinal = new VoltageOut(0);
        shooterVoltageControlKicker = new VoltageOut(0);
        shooterVoltageControlRamp = new VoltageOut(0);
        // .withEnableFOC(false);
        shooterVelocityControlFinal = new VelocityVoltage(0);
        // .withEnableFOC(false);
        shooterVelocityControlKicker = new VelocityVoltage(0);
        // .withEnableFOC(false);
        currentControlFinal = new TorqueCurrentFOC(0);
        currentControlKicker = new TorqueCurrentFOC(0);

        if (left) {

            ShooterConstants.VoltagePID.leftPidConstantsF.apply(shooterFinalMotor,
                    List.of(Slot0Configs.class, TorqueCurrentConfigs.class));
            shooterFinalMotor.getConfigurator().apply(ShooterConstants.leftShooterOutputConfigsF);
            shooterFinalMotor.getConfigurator().apply(ShooterConstants.lfCurrentLimits);
            ShooterConstants.VoltagePID.leftPidConstantsK.apply(shooterKickerMotor,
                    List.of(Slot0Configs.class, TorqueCurrentConfigs.class));
            shooterKickerMotor.getConfigurator().apply(ShooterConstants.leftShooterOutputConfigsK);
            shooterKickerMotor.getConfigurator().apply(ShooterConstants.lkCurrentLimits);
            shooterRampMotor.getConfigurator().apply(ShooterConstants.leftShooterOutputConfigsR);
            shooterRampMotor.getConfigurator().apply(ShooterConstants.lrCurrentLimits);
        } else {

            ShooterConstants.VoltagePID.rightPidConstantsF.apply(shooterFinalMotor,
                    List.of(Slot0Configs.class, TorqueCurrentConfigs.class));
            shooterFinalMotor.getConfigurator().apply(ShooterConstants.rightShooterOutputConfigsF);
            shooterFinalMotor.getConfigurator().apply(ShooterConstants.rfCurrentLimits);
            ShooterConstants.VoltagePID.rightPidConstantsK.apply(shooterKickerMotor,
                    List.of(Slot0Configs.class, TorqueCurrentConfigs.class));
            shooterKickerMotor.getConfigurator().apply(ShooterConstants.rightShooterOutputConfigsK);
            shooterKickerMotor.getConfigurator().apply(ShooterConstants.rkCurrentLimits);
            shooterRampMotor.getConfigurator().apply(ShooterConstants.rightShooterOutputConfigsR);
            shooterRampMotor.getConfigurator().apply(ShooterConstants.rrCurrentLimits);
        }

        positionFinal = shooterFinalMotor.getPosition();
        velocityFinal = shooterFinalMotor.getVelocity();
        accelFinal = shooterFinalMotor.getAcceleration();
        voltageFinal = shooterFinalMotor.getMotorVoltage();
        currentFinal = shooterFinalMotor.getStatorCurrent();
        tempFinal = shooterKickerMotor.getDeviceTemp();
        positionKicker = shooterKickerMotor.getPosition();
        velocityKicker = shooterKickerMotor.getVelocity();
        accelKicker = shooterKickerMotor.getAcceleration();
        voltageKicker = shooterKickerMotor.getMotorVoltage();
        currentKicker = shooterKickerMotor.getStatorCurrent();
        tempKicker = shooterKickerMotor.getDeviceTemp();
        voltageRamp = shooterRampMotor.getMotorVoltage();
        tempRamp = shooterRampMotor.getDeviceTemp();
        currentRamp = shooterRampMotor.getStatorCurrent();
        velocityRamp = shooterRampMotor.getVelocity();

        BaseStatusSignal.setUpdateFrequencyForAll(250, velocityFinal, velocityKicker,velocityRamp, accelFinal, accelKicker,
                currentFinal, currentKicker);
        BaseStatusSignal.setUpdateFrequencyForAll(50, positionFinal, positionKicker);
        BaseStatusSignal.setUpdateFrequencyForAll(10, tempFinal, tempKicker, voltageFinal, voltageKicker, voltageRamp,
                tempRamp, currentRamp);

        ParentDevice.optimizeBusUtilizationForAll(shooterFinalMotor, shooterKickerMotor, shooterRampMotor);
    }

    public Command sysIDAuto(boolean isFinal) {
        return isFinal ? sysIDFinalAuton : sysIDKickerAuton;
    }

    public Command getSysIDCommandFinal(Direction dir, boolean isStatic) {
        return sysIDCommandsFinal.get(isStatic).get(dir);
    }

    public Command getSysIDCommandKicker(Direction dir, boolean isStatic) {
        return sysIDCommandsKicker.get(isStatic).get(dir);
    }

    public void runFinalVoltage(double volts) {
        shooterFinalMotor.setControl(shooterVoltageControlFinal.withOutput(volts));
    }

    public void runKickerVoltage(double volts) {
        shooterKickerMotor.setControl(shooterVoltageControlKicker.withOutput(volts));
    }

    public void runRampVoltage(double volts) {
        shooterRampMotor.setControl(shooterVoltageControlRamp.withOutput(volts));
    }

    public void runShooter(AngularVelocity velocityF, AngularVelocity velocityK, double vbusR) {
        shooterTargetVelFinal = velocityF;
        shooterTargetVelKicker = velocityK;
        shooterTargetVbusRamp = vbusR;
        state = (velocityF.baseUnitMagnitude() + velocityK.baseUnitMagnitude() + vbusR == 0) ? ShooterStates.OFF
                : ShooterStates.VELOCITY_SHOT;
        needsReapply = true;
    }
    public void runShooter(AngularVelocity velocityF, double vbusK, double vbusR) {
        shooterTargetVelFinal = velocityF;
        shooterTargetVbusKicker = vbusK;
        shooterTargetVbusRamp = vbusR;
        state = (velocityF.baseUnitMagnitude() + vbusK + vbusR == 0) ? ShooterStates.OFF
                : ShooterStates.TESTING_SHOT;
        needsReapply = true;
    }

    public Command runShooterCommand(AngularVelocity velocityF, AngularVelocity velocityK, double vbusR) {
        return runOnce(() -> {
            shooterTargetVelFinal = velocityF;
            shooterTargetVelKicker = velocityK;
            shooterTargetVbusRamp = vbusR;
            state = (velocityF.baseUnitMagnitude() + velocityK.baseUnitMagnitude() + vbusR == 0) ? ShooterStates.OFF
                    : ShooterStates.VELOCITY_SHOT;
            needsReapply = true;
        });
    }

    public Command runShooterCommand(DoubleSupplier dist, ShooterTable table) {
        return runOnce(() -> {
            var ste = new Vector<>(table.getShooterTable().get(dist.getAsDouble()));
            shooterTargetVelFinal = RPM.of(ste.get(1));
            shooterTargetVelKicker = RPM.of(ste.get(2));
            shooterTargetVbusRamp = ste.get(3);
            state = (shooterTargetVelFinal.baseUnitMagnitude() + shooterTargetVelKicker.baseUnitMagnitude()
                    + shooterTargetVbusRamp == 0) ? ShooterStates.OFF : ShooterStates.VELOCITY_SHOT;
            needsReapply = true;
        });
    }

    public Command runShooterCommand(Current currentF, Current currentK, double vbusR) {
        return runOnce(() -> {
            shooterTargetCurrentFinal = currentF;
            shooterTargetCurrentKicker = currentK;
            shooterTargetVbusRamp = vbusR;
            state = (currentF.baseUnitMagnitude() + currentK.baseUnitMagnitude() + vbusR == 0) ? ShooterStates.OFF
                    : ShooterStates.CURRENT_SHOT;
            needsReapply = true;
        });
    }

    public Command runShooterCommand(Voltage voltageF, Voltage voltageK, double vbusR) {
        return runOnce(() -> {
            shooterTargetVoltageFinal = voltageF;
            shooterTargetVoltageKicker = voltageK;
            shooterTargetVbusRamp = vbusR;
            state = (voltageF.baseUnitMagnitude() + voltageK.baseUnitMagnitude() + vbusR == 0) ? ShooterStates.OFF
                    : ShooterStates.VOLTAGE_SHOT;
            needsReapply = true;
        });
    }

    public Angle getPositionFinal() {
        return positionFinal.getValue();
    }

    public Angle getPositionKicker() {
        return positionKicker.getValue();
    }

    public AngularVelocity getVelocityFinal() {
        return velocityFinal.getValue();
    }

    public AngularVelocity getVelocityKicker() {
        return velocityKicker.getValue();
    }

    public AngularAcceleration getAccelFinal() {
        return accelFinal.getValue();
    }

    public double getAccelFinalRpspspspspspsps() {
        return accelFinal.getValue().in(RotationsPerSecondPerSecond);
    }

    public AngularAcceleration getAccelKicker() {
        return accelKicker.getValue();
    }

    public Command offCommand() {
        return runOnce(() -> {
            shooterTargetVbusFinal = 0;
            shooterTargetVbusKicker = 0;
            shooterTargetVbusRamp = 0;
            state = ShooterStates.OFF;
            needsReapply = true;
        });
    }

    public void off() {
        shooterTargetVbusFinal = 0;
        shooterTargetVbusKicker = 0;
        shooterTargetVbusRamp = 0;
        state = ShooterStates.OFF;
        needsReapply = true;
    }

    public Command runShooterCommand(double vbusF, double vbusK, double vbusR) {
        return runOnce(() -> {
            shooterTargetVbusFinal = vbusF;
            shooterTargetVbusKicker = vbusK;
            shooterTargetVbusRamp = vbusR;
            state = (vbusF + vbusK + vbusR == 0) ? ShooterStates.OFF : ShooterStates.VBUS_SHOT;
            needsReapply = true;
        });
    }

    public Command shootAtPosition(AngularVelocity velocityF, AngularVelocity velocityK, double vbusR) {
        return runOnce(() -> {
            shooterTargetVelFinal = velocityF;
            shooterTargetVelKicker = velocityK;
            shooterTargetVbusRamp = vbusR;
            state = (velocityF.baseUnitMagnitude() + velocityK.baseUnitMagnitude() + vbusR == 0) ? ShooterStates.OFF
                    : ShooterStates.VELOCITY_SHOT;
            needsReapply = true;
        });
    }

    public Command shootAtPosition(Current currentF, Current currentK, double vbusR) {
        return runOnce(() -> {
            shooterTargetCurrentFinal = currentF;
            shooterTargetCurrentKicker = currentK;
            shooterTargetVbusRamp = vbusR;
            state = (currentF.baseUnitMagnitude() + currentK.baseUnitMagnitude() + vbusR == 0) ? ShooterStates.OFF
                    : ShooterStates.CURRENT_SHOT;
            needsReapply = true;
        });
    }

    public Command shootAtPosition(Voltage voltageF, Voltage voltageK, double vbusR) {
        return runOnce(() -> {
            shooterTargetVoltageFinal = voltageF;
            shooterTargetVoltageKicker = voltageK;
            shooterTargetVbusRamp = vbusR;
            state = (voltageF.baseUnitMagnitude() + voltageK.baseUnitMagnitude() + vbusR == 0) ? ShooterStates.OFF
                    : ShooterStates.VOLTAGE_SHOT;
            needsReapply = true;
        });
    }

    public Command shootAtPosition(double vbusF, double vbusK, double vbusR) {
        return runOnce(() -> {
            shooterTargetVbusFinal = vbusF;
            shooterTargetVbusKicker = vbusK;
            shooterTargetVbusRamp = vbusR;
            state = (vbusF + vbusK + vbusR == 0) ? ShooterStates.OFF : ShooterStates.VBUS_SHOT;
            needsReapply = true;
        });
    }

    public void setKickerPID(PIDStruct pid) {
        shooterKickerMotor.getConfigurator().apply(pid.makeSlot0Configs());
    }

    public boolean isShooting() {
        return state != ShooterStates.OFF;
    }

    @Override
    public void periodic() {

        // Robot.batteryLogger.reportUsage((isLeft ? "Left " : "Right ") +
        // "Shooter/Final",
        // shooterFinalMotor.getSupplyCurrent().getValueAsDouble());
        // Robot.batteryLogger.reportUsage((isLeft ? "Left " : "Right ") +
        // "Shooter/Kicker",
        // shooterKickerMotor.getSupplyCurrent().getValueAsDouble());
        // Robot.batteryLogger.reportUsage((isLeft ? "Left " : "Right ") +
        // "Shooter/Ramp",
        // shooterRampMotor.getSupplyCurrent().getValueAsDouble());

        if (needsReapply) {
            needsReapply = false;
            switch (state) {
                case VELOCITY_SHOT:
                    shooterFinalMotor.setControl(shooterVelocityControlFinal
                            .withVelocity(
                                    shooterTargetVelFinal.times(ShooterConstants.SHOOTER_GEAR_RATIO)));

                    shooterKickerMotor.setControl(shooterVelocityControlKicker
                            .withVelocity(
                                    shooterTargetVelKicker.times(ShooterConstants.SHOOTER_GEAR_RATIO)));
             
                    break;

                case TESTING_SHOT:
                    shooterFinalMotor.setControl(shooterVelocityControlFinal
                            .withVelocity(
                                    shooterTargetVelFinal.times(ShooterConstants.SHOOTER_GEAR_RATIO)));

                    shooterKickerMotor.setControl(shooterVbusControlKicker.withOutput(shooterTargetVbusKicker));
                    break;
                    
                case CURRENT_SHOT:
                    shooterFinalMotor.setControl(currentControlFinal
                            .withOutput(shooterTargetCurrentFinal));

                    shooterKickerMotor.setControl(currentControlKicker
                            .withOutput(shooterTargetCurrentKicker));
             
                    break;

                case VOLTAGE_SHOT:
                    shooterFinalMotor.setControl(shooterVoltageControlFinal.withOutput(shooterTargetVoltageFinal));
                    shooterKickerMotor.setControl(shooterVoltageControlKicker.withOutput(shooterTargetVoltageKicker));
              
                    break;

                case VBUS_SHOT:
                    shooterFinalMotor.setControl(shooterVbusControlFinal.withOutput(shooterTargetVbusFinal));
                    shooterKickerMotor.setControl(shooterVbusControlKicker.withOutput(shooterTargetVbusKicker));
                
                    break;

                case OFF:
                    shooterFinalMotor.setControl(shooterVbusControlFinal.withOutput(0));
                    shooterKickerMotor.setControl(shooterVbusControlKicker.withOutput(0));
                    shooterRampMotor.setControl(shooterVbusControlRamp.withOutput(0));
                    break;
            }

            if (state != ShooterStates.OFF) {
                shooterRampMotor.setControl(shooterVbusControlRamp.withOutput(shooterTargetVbusRamp));
            }
        }
        BaseStatusSignal.refreshAll(accelKicker, velocityFinal, velocityKicker, velocityRamp, positionFinal, positionKicker,
                voltageFinal, voltageKicker,
                voltageRamp, currentFinal, currentKicker, currentRamp, tempFinal, tempKicker, tempRamp);
    }

    @Override
    public void simulationPeriodic() {

    }
}