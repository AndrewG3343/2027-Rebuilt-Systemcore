package frc.robot.subsystems;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Rotations;

import java.util.function.BooleanSupplier;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;

import org.wpilib.epilogue.Logged;
import org.wpilib.units.AngleUnit;
import org.wpilib.units.Measure;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;
import org.wpilib.command2.Command;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.Trigger;
import frc.robot.Constants.InfeedRackConstants;
import frc.robot.Robot;
import frc.robot.util.MiscUtils;

@Logged
public class InfeedRack extends SubsystemBase {

    private static final double HOMING_VBUS = -0.2; // TODO: make real
    private static final double HOME_POSITION = 1;// make real
    private static final double ZERO_CURRENT_THRESHOLD = 50.0; // TODO: make real
    private static final double CRUNCH_CURRENT_THRESHOLD = 90.0; // TODO: make real
    private static final double HOMING_DEBOUNCE = 0.5;
    public static final double CRUNCH_VBUS = 0.2;

    private final TalonFX motor;
    private final DutyCycleOut vbusControl;
    private final VoltageOut voltageControl;
    private final PositionVoltage pidControl;
    private double targetVoltage = 0;
    private double recrunchTimer = 0;
    private double targetVbus = 0;
    private Angle targetPosition = Rotations.of(0);
    private boolean needsReapply = false;

    private final StatusSignal<Voltage> voltage;
    private final StatusSignal<Current> current;
    private final StatusSignal<Temperature> temp;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Angle> position;

    private Angle agitateTargetCenter = Rotations.of(0), agitateTargetAmplitude = Rotations.of(0);
    private Frequency agitateTargetFreq = Hertz.of(0);
    private int agitateTime = 0;
    private int returnToStartInc = -1;
    private boolean firstReturnCycle = true;
    private boolean endPullInProgressive = false;
    private boolean needDecr = false;
    private double nudgeableRackVbus = 0.25;
    private boolean useSoftLimits = true;

    private final Trigger isHomeTrigger = new Trigger(this::isAtHome).debounce(HOMING_DEBOUNCE);

    private static final double MAX_OUT = 13.97; // should be 13.3

    public enum InfeedRackStates {
        RUN_VBUS,
        RUN_VOLTAGE,
        POSITION,
        AGITATE,
        PULL_IN_PROGRESSIVE,
        HOMING,
        SMOOSH,
        CRUNCH,
        DECRUNCH,
        HOLD_OUT,
        OFF;
    }

    public enum HomingStates {
        INIT,
        MOVING,
        AT_HOME,
        DONE;
    }

    private InfeedRackStates state = InfeedRackStates.OFF;
    private HomingStates homingState = HomingStates.INIT;

    public enum InfeedRackPositions {
        IN(4),
        OUT_25(MAX_OUT * .25),
        OUT_50(MAX_OUT * .50),
        OUT_75(MAX_OUT * .75),
        OUT_HOLD(MAX_OUT * .97),
        OUT(MAX_OUT);

        private double positionRot;

        InfeedRackPositions(double positionRot) {
            this.positionRot = positionRot;
        }
    }

    public InfeedRack() {
        motor = new TalonFX(InfeedRackConstants.CAN_ID, InfeedRackConstants.BUS);

        motor.getConfigurator().apply(InfeedRackConstants.motorConfigs);
        motor.getConfigurator().apply(InfeedRackConstants.currConfigs);
        motor.getConfigurator().apply(InfeedRackConstants.softLimits);

        vbusControl = new DutyCycleOut(0);
        voltageControl = new VoltageOut(0);
        pidControl = new PositionVoltage(0);

        motor.getConfigurator().apply(InfeedRackConstants.pidConstants.makeSlot0Configs());

        voltage = motor.getMotorVoltage();
        current = motor.getStatorCurrent();
        temp = motor.getDeviceTemp();
        velocity = motor.getVelocity();
        position = motor.getPosition();

        BaseStatusSignal.setUpdateFrequencyForAll(200, position, current);
        BaseStatusSignal.setUpdateFrequencyForAll(10, voltage, temp, velocity);

        motor.optimizeBusUtilization();
    }

    public void changeCrunchVbus(double delta) {
      nudgeableRackVbus += delta;
    }
    
    public Command crunchVbus() {
        return runOnce(() -> {
            targetVbus = -nudgeableRackVbus;
            state = nudgeableRackVbus == 0 ? InfeedRackStates.OFF : InfeedRackStates.CRUNCH;
            needsReapply = true;
        });
    }

    public BooleanSupplier needGoOut() {
        return () -> motor.getPosition(true).getValue().in(Rotations) <= InfeedRackPositions.OUT_50.positionRot;
    }

    public boolean isAllTheWayOut() {
        return motor.getPosition(true).getValue().in(Rotations) >= InfeedRackPositions.OUT_HOLD.positionRot;
    }

    public void resetTele() {
        runToPos(InfeedRackPositions.OUT);
    }

    public double getMotorPosition() {
        return motor.getPosition().getValueAsDouble();
    }

    public Command deCrunchVbus() {
        return runOnce(() -> {
            state = InfeedRackStates.DECRUNCH;
            needsReapply = true;
        });
    }

    public Command reZeroCommand() {
        return runOnce(() -> {
            state = InfeedRackStates.HOMING;
            homingState = HomingStates.INIT;
            needsReapply = true;
        });
    }

    public void runToPos(InfeedRackPositions position) {
        targetPosition = Rotations.of(position.positionRot);
        state = InfeedRackStates.POSITION;
        needsReapply = true;
    }

    public Command runToPosCommand(InfeedRackPositions position) {
        return runOnce(() -> runToPos(position));
    }

    public Command runToPositionAngle(Angle position) {
        return runOnce(() -> {
            targetPosition = position;
            state = InfeedRackStates.POSITION;
            needsReapply = true;
        });
    }

    public Command agitateCommand(Angle center, Angle amplitude, Frequency freq) {
        return runOnce(() -> {
            agitateTime = 0;
            agitateTargetCenter = center;
            agitateTargetAmplitude = amplitude;
            agitateTargetFreq = freq;
            state = InfeedRackStates.AGITATE;
            needsReapply = true;
        });
    }

    // TODO: refactor into actual state
    public Command pullInProgressive(Angle start, Angle step, double periodSeconds, double pullRatio) {
        return runOnce(() -> {
            agitateTime = 0;
            state = InfeedRackStates.PULL_IN_PROGRESSIVE;
            motor.setControl(pidControl.withPosition(motor.getPosition(true).getValue()));
            returnToStartInc = -1;
        }).andThen(run(() -> {
            if (endPullInProgressive)
                return;
            double secs = agitateTime * Robot.DEFAULT_PERIOD;
            Angle newStart = start.minus(step.times(Math.max(0, returnToStartInc)));
            Angle progressivePullTarget = start.minus(step.times(Math.ceil(secs / periodSeconds)));
            Measure<AngleUnit> target;
            if (secs % periodSeconds < pullRatio * periodSeconds) {
                target = MiscUtils.lerp(newStart, progressivePullTarget,
                        (secs % periodSeconds) / (pullRatio * periodSeconds));
                if (!firstReturnCycle)
                    firstReturnCycle = true;
            } else {
                if (firstReturnCycle) {
                    returnToStartInc++;
                    firstReturnCycle = false;
                }
                target = MiscUtils.lerp(progressivePullTarget, newStart,
                        (secs % periodSeconds - pullRatio * periodSeconds) / ((1 - pullRatio) * periodSeconds));
            }
            if (((Angle) target).in(Rotations) < InfeedRackPositions.IN.positionRot)
                endPullInProgressive = true;
            motor.setControl(pidControl.withPosition((Angle) target));
            agitateTime++;
        })).finallyDo(() -> {
            motor.setControl(pidControl.withPosition(motor.getPosition(true).getValue()));
            state = InfeedRackStates.POSITION;
        });
    }

    public Command smooshCommand() {
        return runOnce(() -> {
            state = InfeedRackStates.SMOOSH;
            needsReapply = true;
        });
    }

    public Command runVbusCommand(double vbus) {
        return runOnce(() -> {
            targetVbus = vbus;
            state = vbus == 0 ? InfeedRackStates.OFF : InfeedRackStates.RUN_VBUS;
            useSoftLimits = true;
            needsReapply = true;

        });
    }

    public Command runVbusEmergencyCommand(double vbus) {
        return runOnce(() -> {
            targetVbus = vbus;
            state = (vbus == 0) ? InfeedRackStates.OFF : InfeedRackStates.RUN_VBUS;
            useSoftLimits = false;
            needsReapply = true;

        });
    }

    public Command runVoltageCommand(double volts) {
        return runOnce(() -> {
            targetVoltage = volts;
            state = volts == 0 ? InfeedRackStates.OFF : InfeedRackStates.RUN_VOLTAGE;
            useSoftLimits = true;
            needsReapply = true;
        });
    }

    public void agitatePeriodic() {
        Angle targetAngle = agitateTargetCenter
                .plus(agitateTargetAmplitude.times(
                        Math.sin(2 * Math.PI * agitateTargetFreq.in(Hertz) * agitateTime * Robot.DEFAULT_PERIOD)));
        motor.setControl(pidControl.withPosition(targetAngle));
        agitateTime++;
    }

    private boolean isAtHome() {
        return (state == InfeedRackStates.HOMING && current.getValueAsDouble() >= ZERO_CURRENT_THRESHOLD);
    }

    private void homingStateMachine() {
        switch (homingState) {
            case INIT:
                motor.setControl(vbusControl.withOutput(HOMING_VBUS).withIgnoreSoftwareLimits(true));
                homingState = HomingStates.MOVING;
                break;
            case MOVING:
                motor.setControl(vbusControl.withOutput(HOMING_VBUS).withIgnoreSoftwareLimits(true));
                if (isHomeTrigger.getAsBoolean() == true) {
                    homingState = HomingStates.AT_HOME;
                }
                break;
            case AT_HOME:
                motor.setControl(vbusControl.withOutput(0.0).withIgnoreSoftwareLimits(true));
                motor.setPosition(0);
                homingState = HomingStates.DONE;
                break;
            case DONE:
                targetPosition = Rotations.of(HOME_POSITION);
                state = InfeedRackStates.POSITION;
                needsReapply = true;
                break;
        }
    }

    @Override
    public void periodic() {

        // Robot.batteryLogger.reportUsage("InfeedRack", motor.getSupplyCurrent().getValueAsDouble());

        if (needsReapply) {
            needsReapply = false;
            switch (state) {
                case POSITION:
                    motor.setControl(pidControl
                            .withPosition(targetPosition));
                    needsReapply = true;
                    if (!needGoOut().getAsBoolean() && targetPosition.in(Rotations) == InfeedRackPositions.OUT.positionRot && Math
                            .abs(motor.getPosition().getValue().in(Rotations) - targetPosition.in(Rotations)) < 1) {
                        state = InfeedRackStates.HOLD_OUT;
                        needDecr = true;
                    }
                    break;
                case OFF:
                    motor.setControl(vbusControl.withOutput(targetVbus).withIgnoreSoftwareLimits(false));
                    useSoftLimits = true;
                    break;
                case RUN_VBUS:
                    motor.setControl(vbusControl.withOutput(targetVbus).withIgnoreSoftwareLimits(!useSoftLimits));
                    needsReapply = true;
                    break;
                case CRUNCH:
                    motor.setControl(vbusControl.withOutput(targetVbus).withIgnoreSoftwareLimits(false));
                    if (position.refresh().getValue().lt(Rotations.of(4))) {
                        targetPosition = Rotations.of(4.5);
                        state = InfeedRackStates.POSITION;
                    }
                    needsReapply = true;
                    break;
                case AGITATE:
                    agitatePeriodic();
                    needsReapply = true;
                    break;
                case HOMING:
                    needsReapply = true;
                    homingStateMachine();
                    break;
                case PULL_IN_PROGRESSIVE:
                    break;
                case SMOOSH:
                    break;
                case HOLD_OUT:
                    if (needDecr) {
                        motor.setControl(vbusControl.withOutput(.35).withIgnoreSoftwareLimits(true));
                        if (motor.getStatorCurrent(true).getValueAsDouble() >= ZERO_CURRENT_THRESHOLD && motor
                                .getPosition(true).getValue().in(Rotations) >= InfeedRackPositions.OUT.positionRot) {
                            needDecr = false;
                        }
                    } else {
                        motor.setControl(vbusControl.withOutput(0));
                        if (motor.getPosition(true).getValue()
                                .in(Rotations) <= InfeedRackPositions.OUT_HOLD.positionRot) {
                            needDecr = true;
                        }
                    }
                    needsReapply = true;
                    break;
                case DECRUNCH:
                    motor.setControl(vbusControl.withOutput(CRUNCH_VBUS).withIgnoreSoftwareLimits(true));
                    if (motor.getStatorCurrent(true).getValueAsDouble() >= ZERO_CURRENT_THRESHOLD && motor
                            .getPosition(true).getValue().in(Rotations) >= InfeedRackPositions.OUT.positionRot) {
                        targetVbus = 0;
                        state = InfeedRackStates.RUN_VBUS;
                    }
                    needsReapply = true;
                    break;
                case RUN_VOLTAGE:
                    motor.setControl(voltageControl.withOutput(targetVoltage));
                    break;
            }
        }

        BaseStatusSignal.refreshAll(voltage, current, temp, position, velocity);
    }
}
