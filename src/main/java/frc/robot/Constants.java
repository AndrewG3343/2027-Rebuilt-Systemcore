// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Seconds;

import org.wpilib.hardware.bus.CANPort;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.OpenLoopRampsConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.units.measure.Time;
import frc.robot.util.MiscUtils;
import frc.robot.util.PIDStruct;

public final class Constants {

        public static final double FIELD_WIDTH = 16.54;
        public static final double FIELD_HEIGHT = 8.07;
        public static final Pose2d CLIMBER_POSE_BLUE = new Pose2d(14.547, 4.289, Rotation2d.fromDegrees(0));
        public static final Pose2d CLIMBER_POSE_IN_BLUE = new Pose2d(15.067, 4.289, Rotation2d.fromDegrees(0));
        public static final Pose2d CLIMBER_POSE_RED = new Pose2d(14.547, 3.781, Rotation2d.fromDegrees(0));
        public static final Pose2d CLIMBER_POSE_IN_RED = new Pose2d(15.067, 3.781, Rotation2d.fromDegrees(0));
        public static final Pose3d HUB_POSE_BLUE = new Pose3d(4.623, 4.035, 1.8288, Rotation3d.ZERO);
        public static final Pose3d HUB_POSE_RED = new Pose3d(11.917, 4.035, 1.8288, Rotation3d.ZERO);
        public static final Pose2d SHUTTLE_POSE_BD = new Pose2d(1.8, 6.8, Rotation2d.ZERO);
        public static final Pose2d SHUTTLE_POSE_RD = new Pose2d(14.9, 1., Rotation2d.ZERO);
        public static final Pose2d SHUTTLE_POSE_BO = new Pose2d(1.8, 1., Rotation2d.ZERO);
        public static final Pose2d SHUTTLE_POSE_RO = new Pose2d(14.9, 6.8, Rotation2d.ZERO);

        public static Pose2d getClimbPose() {
                if (MiscUtils.isAllianceBlue())
                        return CLIMBER_POSE_BLUE;
                return CLIMBER_POSE_RED;
        }

        public static Pose2d getClimbInPose() {
                if (MiscUtils.isAllianceBlue())
                        return CLIMBER_POSE_IN_BLUE;
                return CLIMBER_POSE_IN_RED;
        }

        public static Pose3d getHubPose() {
                if (MiscUtils.isAllianceBlue())
                        return HUB_POSE_BLUE;
                return HUB_POSE_RED;
        }

        public static Pose2d getShuttlePoseDepot() {
                if (MiscUtils.isAllianceBlue())
                        return SHUTTLE_POSE_BD;
                return SHUTTLE_POSE_RD;
        }

        public static Pose2d getShuttlePose(boolean isDepot) {
                return isDepot ? getShuttlePoseDepot() : getShuttlePoseOutpost();
        }

        public static Pose2d getShuttlePoseOutpost() {
                if (MiscUtils.isAllianceBlue())
                        return SHUTTLE_POSE_BO;
                return SHUTTLE_POSE_RO;
        }

        public static final CANBus kCanivoreCANbus = new CANBus("canivore");
        public static final CANBus kCANBus0 = new CANBus(CANPort.CAN_S0);
        

        public static class OperatorConstants {
                public static final int kDriverControllerPort = 0;
        }

        public static final class SOTMConstants {
                public static final double SHOOTER_GEAR_RATIO_FINAL = 1;
                public static final double SHOOTER_OUTPUT_EFFICIENCY = 0.85;
                public static final double SHOOTER_WHEEL_RAD = 0.0254;
                public static final double SHOOTER_TO_TARGET = 2;
        }

        public static final class ShooterConstants {
                public static final int LEFT_FINAL_CAN_ID = 28;
                public static final int LEFT_KICKER_CAN_ID = 26;
                public static final int LEFT_RAMP_CAN_ID = 27;
                public static final int RIGHT_FINAL_CAN_ID = 29;
                public static final int RIGHT_KICKER_CAN_ID = 30;
                public static final int RIGHT_RAMP_CAN_ID = 31;
                public static final int HOOD_CAN_ID = 19;

                public static final double SOTM_PERIOD = 0.01;
                public static final double KICKER_SHOOTER_RATIO = 1.0;
                public static final double FINAL_SHOOTER_RATIO = 1.0;
                public static final double HOOD_RATIO = 1.0;

                public static final CurrentLimitsConfigs lfCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs lkCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs lrCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs lpCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs rfCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs rkCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs rrCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs rpCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs pivotCurrentLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);

                public static final CANBus LF_BUS = kCANBus0;
                public static final CANBus LK_BUS = kCANBus0;
                public static final CANBus LR_BUS = kCANBus0;
                public static final CANBus LP_BUS = kCANBus0;
                public static final CANBus RF_BUS = kCANBus0;
                public static final CANBus RK_BUS = kCANBus0;
                public static final CANBus RR_BUS = kCANBus0;
                public static final CANBus RP_BUS = kCANBus0;
                public static final CANBus PIVOT_BUS = kCANBus0;

                public static final class VoltagePID {
                        public static final PIDStruct leftPidConstantsF = new PIDStruct(0.017828, 0, 0, 0, 0, 0, 0, 0,
                                        0.29519, 0,
                                        0.12416, 0.0078859);

                        public static final PIDStruct leftPidConstantsK = new PIDStruct(0.15968, 0, 0, 0, 0, 0, 0, 0,
                                        0.2384, 0,
                                        0.12457, 0.015795);

                        public static final PIDStruct leftPidConstantsKVroom = new PIDStruct(5, 0, 0, 0, 0, 0, 0, 0,
                                        0.19527, 0,
                                        0.12312, 0.01721);

                        public static final PIDStruct rightPidConstantsF = new PIDStruct(0.002099, 0, 0, 0, 0, 0, 0, 0,
                                        0.29974, 0,
                                        0.12618, 0.0077253);

                        public static final PIDStruct rightPidConstantsK = new PIDStruct(0.15968, 0, 0, 0, 0, 0, 0, 0,
                                        0.2384, 0,
                                        0.12457, 0.015795);

                        public static final PIDStruct rightPidConstantsKVroom = new PIDStruct(5, 0, 0, 0, 0, 0, 0,
                                        0,
                                        0.19527, 0,
                                        0.12386, 0.13824);
                }

                public static final class CurrentPID {
                        public static final PIDStruct leftPidConstantsF = new PIDStruct(8, 0, 0, 0, 0, 0, -80, 80, 15,
                                        0, 0,
                                        0);
                        public static final PIDStruct leftPidConstantsK = new PIDStruct(8, 0, 0, 0, 0, 0, -80, 80, 10,
                                        0, 0, 0);
                        public static final PIDStruct rightPidConstantsF = new PIDStruct(8, 0, 0, 0, 0, 0, -80, 80, 15,
                                        0, 0,
                                        0);
                        public static final PIDStruct rightPidConstantsK = new PIDStruct(8, 0, 0, 0, 0, 0, -80, 80, 10,
                                        0, 0, 0);
                }

                public static final PIDStruct pidConstantsPivot = new PIDStruct(10, 0, 0.1, 0, 0, 0, 0, 0, 0, 0, 0, 0);
                public static final double PIVOT_GEAR_RATIO = 1;
                public static final double SHOOTER_GEAR_RATIO = 1;
                public static final MotorOutputConfigs leftShooterOutputConfigsF = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive);
                public static final MotorOutputConfigs leftShooterOutputConfigsK = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive);
                public static final MotorOutputConfigs rightShooterOutputConfigsF = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.CounterClockwise_Positive);
                public static final MotorOutputConfigs rightShooterOutputConfigsK = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.CounterClockwise_Positive);
                public static final MotorOutputConfigs leftShooterOutputConfigsR = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.CounterClockwise_Positive);
                public static final MotorOutputConfigs rightShooterOutputConfigsR = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive);
                public static final MotorOutputConfigs pivotOutputConfigs = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Brake)
                                .withInverted(InvertedValue.Clockwise_Positive);
                public static final SoftwareLimitSwitchConfigs pivotBounds = new SoftwareLimitSwitchConfigs()
                                .withReverseSoftLimitEnable(true).withReverseSoftLimitThreshold(0.25)
                                .withForwardSoftLimitEnable(true).withForwardSoftLimitThreshold(7.9);

                public static final double[] PIVOT_ANGLE_RANGE = new double[] { 7, 40 };
                public static final double[] PIVOT_ROT_RANGE = new double[] { 0, 7.67 };

                public static final double HOPPER_EMPTY_SHOOTING_GAP_THRESHOLD = 0.25;
        }

        public static final class InfeedConstants {
                public static final int CAN_ID = 24;
                public static final CANBus BUS = kCANBus0;
                public static final MotorOutputConfigs motorConfigs = new MotorOutputConfigs()
                                .withInverted(InvertedValue.CounterClockwise_Positive)
                                .withNeutralMode(NeutralModeValue.Brake);
                public static final CurrentLimitsConfigs currConfigsBig = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(120)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs currConfigs = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
        }

        public static final class InfeedRackConstants {
                public static final int CAN_ID = 22;
                public static final PIDStruct pidConstants = new PIDStruct(1.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0);
                public static final double INFEED_GEAR_RATIO = 1;
                public static final CANBus BUS = kCANBus0;
                public static final MotorOutputConfigs motorConfigs = new MotorOutputConfigs()
                                .withInverted(InvertedValue.Clockwise_Positive)
                                .withNeutralMode(NeutralModeValue.Brake);

                public static final CurrentLimitsConfigs currConfigs = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final SoftwareLimitSwitchConfigs softLimits = new SoftwareLimitSwitchConfigs()
                                .withReverseSoftLimitEnable(true).withReverseSoftLimitThreshold(4);
        }

        public static final class LEDConstants {
                public static final int CAN_ID = 0;
                public static final int ledCount = 60;
                public static final CANBus BUS = kCANBus0;
        }

        public static final class ClimberConstants {
                public static final int CAN_ID = 0;
                public static final PIDStruct pidConstants = PIDStruct.empty;
                public static final double CLIMBER_GEAR_RATIO = 1;
                public static final CANBus BUS = kCANBus0;
        }

        public static final class PoofsConstants {
                public static final int FLOOR_CAN_ID = 20;
                public static final int FUNNEL_CAN_ID_LEFT = 25;
                public static final int FUNNEL_CAN_ID_RIGHT = 23;
                public static final int STAR_CAN_ID = 21;
                public static final CANBus FUNNEL_BUS_LEFT = kCANBus0;
                public static final CANBus FUNNEL_BUS_RIGHT = kCANBus0;
                public static final CANBus RF_BUS = kCANBus0;
                public static final CANBus ROLLER_BUS = kCANBus0;
                public static final CANBus STAR_BUS = kCANBus0;
                public static final MotorAlignmentValue funnelsAlignment = MotorAlignmentValue.Opposed;

                public static final MotorOutputConfigs floorConfigs = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive);

                public static final MotorOutputConfigs starConfigs = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive);

                public static final MotorOutputConfigs funnelConfigsLeft = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast)
                                .withInverted(InvertedValue.Clockwise_Positive);

                public static final MotorOutputConfigs funnelConfigsRight = new MotorOutputConfigs()
                                .withNeutralMode(NeutralModeValue.Coast);

                public static final CurrentLimitsConfigs funnelCurrLimitsLeft = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs funnelCurrLimitsRight = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs starCurrLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(60)
                                .withStatorCurrentLimitEnable(true);
                public static final CurrentLimitsConfigs floorCurrLimits = new CurrentLimitsConfigs()
                                .withStatorCurrentLimit(80)
                                .withStatorCurrentLimitEnable(true);
                public static final OpenLoopRampsConfigs floorRampConfigs = new OpenLoopRampsConfigs()
                                .withDutyCycleOpenLoopRampPeriod(.15);

                public static final double STRAWBERRY_JAM_THRESHOLD = 80;

        }

        public static final class LimelightConstants {
                public static final double LIMELIGHT_PERIODIC = 0.005;
        }

        public static final class AutonDelayConstants {
                private static final double GOOD_BOY_LEFT_TIME = 4 + .25;
                private static final double GOOD_BOY_RIGHT_TIME = 3 + .25;
                private static final double GOOD_COMMS_LEFT_TIME = 5.5 + .25;
                private static final double GOOD_COMMS_RIGHT_TIME = 4.5 + .25;
                private static final double NICHE_COMMS_TIME = 5.5 + .25;
                public static final Time GOOD_BOY_LEFT_FIRST_PATH_DURATION = Seconds.of(GOOD_BOY_LEFT_TIME);
                public static final Time GOOD_BOY_RIGHT_FIRST_PATH_DURATION = Seconds.of(GOOD_BOY_RIGHT_TIME);
                public static final Time GOOD_COMMS_LEFT_FIRST_PATH_DURATION = Seconds.of(GOOD_COMMS_LEFT_TIME);
                public static final Time GOOD_COMMS_RIGHT_FIRST_PATH_DURATION = Seconds.of(GOOD_COMMS_RIGHT_TIME);
                public static final Time REALLY_GOOD_COMMS_FIRST_PATH_DURATION = Seconds.of(NICHE_COMMS_TIME);
        }
}
