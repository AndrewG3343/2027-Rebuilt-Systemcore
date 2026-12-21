package frc.robot.util;

import java.util.ArrayList;
import java.util.List;

import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.Slot1Configs;
import com.ctre.phoenix6.configs.Slot2Configs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TorqueCurrentConfigs;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.StaticFeedforwardSignValue;

import org.wpilib.math.controller.ArmFeedforward;
import org.wpilib.math.controller.ElevatorFeedforward;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;

public record PIDStruct(double kP, double kI, double kD, double maxVel, double maxAccel, double maxJerk,
        double maxTourqueReverseAmps, double maxTourqueForwardAmps, double kS, double kG, double kV, double kA) {

    public static final PIDStruct empty = new PIDStruct(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
            
    public PIDController makeController() {
        return new PIDController(kP, kI, kD);
    }

    public List<StatusCode> apply(TalonFX motor, List<Class<?>> configTypes) {
        List<StatusCode> codes = new ArrayList<>();
        var configurator = motor.getConfigurator();
        if (configTypes.contains(SlotConfigs.class))
            codes.add(configurator.apply(makeSlotConfigs()));
        if (configTypes.contains(Slot0Configs.class))
            codes.add(configurator.apply(makeSlot0Configs()));
        if (configTypes.contains(Slot1Configs.class))
            codes.add(configurator.apply(makeSlot1Configs()));
        if (configTypes.contains(Slot2Configs.class))
            codes.add(configurator.apply(makeSlot2Configs()));
        if (configTypes.contains(TorqueCurrentConfigs.class))
            codes.add(configurator.apply(makeTCConfigs()));
        if (configTypes.contains(MotionMagicConfigs.class))
            codes.add(configurator.apply(makeMMConfigs()));
        return codes;
    }

    public List<StatusCode> apply(TalonFX motor, List<Class<?>> configTypes, double timeoutSeconds) {
        List<StatusCode> codes = new ArrayList<>();
        var configurator = motor.getConfigurator();
        if (configTypes.contains(SlotConfigs.class))
            codes.add(configurator.apply(makeSlotConfigs(), timeoutSeconds));
        if (configTypes.contains(Slot0Configs.class))
            codes.add(configurator.apply(makeSlot0Configs(), timeoutSeconds));
        if (configTypes.contains(Slot1Configs.class))
            codes.add(configurator.apply(makeSlot1Configs(), timeoutSeconds));
        if (configTypes.contains(Slot2Configs.class))
            codes.add(configurator.apply(makeSlot2Configs(), timeoutSeconds));
        if (configTypes.contains(TorqueCurrentConfigs.class))
            codes.add(configurator.apply(makeTCConfigs(), timeoutSeconds));
        if (configTypes.contains(MotionMagicConfigs.class))
            codes.add(configurator.apply(makeMMConfigs(), timeoutSeconds));
        return codes;
    }

    public List<StatusCode> apply(TalonFX motor, List<Class<?>> configTypes, double timeoutSeconds, GravityTypeValue gv, StaticFeedforwardSignValue sv) {
        List<StatusCode> codes = new ArrayList<>();
        var configurator = motor.getConfigurator();
        if (configTypes.contains(SlotConfigs.class))
            codes.add(configurator.apply(makeSlotConfigs(gv, sv), timeoutSeconds));
        if (configTypes.contains(Slot0Configs.class))
            codes.add(configurator.apply(makeSlot0Configs(gv, sv), timeoutSeconds));
        if (configTypes.contains(Slot1Configs.class))
            codes.add(configurator.apply(makeSlot1Configs(gv, sv), timeoutSeconds));
        if (configTypes.contains(Slot2Configs.class))
            codes.add(configurator.apply(makeSlot2Configs(gv, sv), timeoutSeconds));
        if (configTypes.contains(TorqueCurrentConfigs.class))
            codes.add(configurator.apply(makeTCConfigs(), timeoutSeconds));
        if (configTypes.contains(MotionMagicConfigs.class))
            codes.add(configurator.apply(makeMMConfigs(), timeoutSeconds));
        return codes;
    }

    public ProfiledPIDController makeProfiledPIDController() {
        return new ProfiledPIDController(kP, kI, kD, new TrapezoidProfile.Constraints(maxVel, maxAccel));
    }

    public ElevatorFeedforward makeElevatorFeedforward() {
        return new ElevatorFeedforward(kS, kG, kV, kA);
    }

    public ArmFeedforward makeArmFeedforward() {
        return new ArmFeedforward(kS, kG, kV, kA);
    }

    public MotionMagicConfigs makeMMConfigs() {
        return new MotionMagicConfigs().withMotionMagicCruiseVelocity(maxVel).withMotionMagicAcceleration(maxAccel)
                .withMotionMagicJerk(maxJerk);
    }

    public TorqueCurrentConfigs makeTCConfigs() {
        return new TorqueCurrentConfigs().withPeakForwardTorqueCurrent(maxTourqueForwardAmps)
                .withPeakReverseTorqueCurrent(maxTourqueReverseAmps);
    }

    public SlotConfigs makeSlotConfigs(GravityTypeValue gravityType, StaticFeedforwardSignValue staticFFSign) {
        return new SlotConfigs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withGravityType(gravityType)
                .withKV(kV).withKA(kA).withStaticFeedforwardSign(staticFFSign);
    }

    public SlotConfigs makeSlotConfigs(GravityTypeValue gravityType) {
        return new SlotConfigs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withGravityType(gravityType)
                .withKV(kV).withKA(kA);
    }

    public SlotConfigs makeSlotConfigs() {
        return new SlotConfigs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withKV(kV).withKA(kA);
    }

    public Slot0Configs makeSlot0Configs(GravityTypeValue gravityType, StaticFeedforwardSignValue staticFFSign) {
        return new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withGravityType(gravityType)
                .withKV(kV).withKA(kA).withStaticFeedforwardSign(staticFFSign);
    }

    public Slot0Configs makeSlot0Configs(GravityTypeValue gravityType) {
        return new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withGravityType(gravityType)
                .withKV(kV).withKA(kA);
    }

    public Slot0Configs makeSlot0Configs() {
        return new Slot0Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withKV(kV).withKA(kA);
    }
    public Slot1Configs makeSlot1Configs(GravityTypeValue gravityType, StaticFeedforwardSignValue staticFFSign) {
        return new Slot1Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withGravityType(gravityType)
                .withKV(kV).withKA(kA).withStaticFeedforwardSign(staticFFSign);
    }

    public Slot1Configs makeSlot1Configs(GravityTypeValue gravityType) {
        return new Slot1Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withGravityType(gravityType)
                .withKV(kV).withKA(kA);
    }

    public Slot1Configs makeSlot1Configs() {
        return new Slot1Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withKV(kV).withKA(kA);
    }
    public Slot2Configs makeSlot2Configs(GravityTypeValue gravityType, StaticFeedforwardSignValue staticFFSign) {
        return new Slot2Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withGravityType(gravityType)
                .withKV(kV).withKA(kA).withStaticFeedforwardSign(staticFFSign);
    }

    public Slot2Configs makeSlot2Configs(GravityTypeValue gravityType) {
        return new Slot2Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withGravityType(gravityType)
                .withKV(kV).withKA(kA);
    }

    public Slot2Configs makeSlot2Configs() {
        return new Slot2Configs().withKP(kP).withKI(kI).withKD(kD).withKS(kS).withKG(kG).withKV(kV).withKA(kA);
    }
}