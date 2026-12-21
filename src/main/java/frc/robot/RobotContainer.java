// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.
package frc.robot;

import static org.wpilib.units.Units.Feet;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Seconds;

import java.util.Optional;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import org.wpilib.epilogue.Logged;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.numbers.N3;
import org.wpilib.math.util.Units;
import org.wpilib.units.measure.Distance;
import org.wpilib.units.measure.Time;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.XboxController.Axis;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.ScheduleCommand;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import frc.robot.Constants.AutonDelayConstants;
import frc.robot.ShooterSquared.ShooterTable;
import frc.robot.ShooterSquared.ShuttleMode;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.Floor;
import frc.robot.subsystems.Infeed;
import frc.robot.subsystems.InfeedRack;
import frc.robot.subsystems.InfeedRack.InfeedRackPositions;
import frc.robot.subsystems.Limelightcamera;
import frc.robot.subsystems.ShooterHood;
import frc.robot.util.DashboardNumber;
import frc.robot.util.MiscUtils;
import frc.robot.util.SOTMBetterThanGabe;
import frc.robot.util.SOTMCalculator;
import frc.robot.util.ShiftUtil;
import frc.robot.util.VisionUtil;
import com.limelightvision.PoseEstimate;

@Logged
public class RobotContainer {
        private final Limelightcamera ll4iv = new Limelightcamera("limelight-fouriv", Optional.empty());
        private final Limelightcamera ll4v = new Limelightcamera("limelight-fourv", Optional.empty());
        private final Limelightcamera ll4vi = new Limelightcamera("limelight-fourvi", Optional.empty());
        private final CommandXboxController driverController = new CommandXboxController(0);
        private final CommandXboxController operatorController = new CommandXboxController(1);
        private final CommandXboxController emergencyController = new CommandXboxController(2);
        private final Selectable<Command> autoChooser;
        private final DashboardNumber autonDelay;
        public final Infeed infeed = new Infeed();
        public final Floor floor = new Floor();
        public final InfeedRack infeedRack = new InfeedRack();
        public final ShooterSquared shooterSquared = new ShooterSquared();
        public final ShooterHood hood = new ShooterHood();
        public SOTMBetterThanGabe sOTMBG = new SOTMBetterThanGabe(shooterSquared);
        public boolean pigeonConnected = false;
        public boolean isSOTM = false;
        public double hoodManPosRot = 4;
        public Distance manualSTDistance = Feet.of(9.0);
        public boolean isShootingManual = false;
        public Distance nudgeShooterDistance = Feet.of(0);
        public static final double STD_DEVS_XY_GOOD = 0.1;
        public static final double STD_DEVS_XY_BAD = 0.5;
        public static final Time CRUNCH_DELAY = Seconds.of(1.2);
        public Vector<N3> stddevs = VecBuilder.fill(STD_DEVS_XY_GOOD, STD_DEVS_XY_GOOD, Double.MAX_VALUE);

        // public NudgableValue<Distance> nudgeShooterDist = new
        // NudgableValue<>(Feet.of(0), (d, o) -> d.plus(o));
        public double nudgeTargetVbusRack = .4;

        private final ShiftUtil shiftTracker = new ShiftUtil();

        public boolean needResetAfterAuton = false;

        private Trigger jam = new Trigger(floor.isJammed()).debounce(0.5);
        private double MaxSpeed = 1.0 * TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // kSpeedAt12Volts desired
        // top
        // speed
        private double MaxAngularRate = RotationsPerSecond.of(1).in(RadiansPerSecond); // 3/4 of a rotation per
        // second
        // max angular velocity

        public enum DTBaseSpeed {
                NORMAL(0.3, true),
                SLOW(0.2, false);

                public double speed;
                private boolean doScale;

                DTBaseSpeed(double speed, boolean doScale) {
                        this.speed = speed;
                        this.doScale = doScale;
                }

                public boolean shouldScale() {
                        return doScale;
                }
        }

        private DTBaseSpeed baseSpeed = DTBaseSpeed.NORMAL;
        /* Setting up bindings for necessary control of the swerve drive platform */
        private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
                        .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1) // Add a 10% deadband
                        .withDriveRequestType(DriveRequestType.OpenLoopVoltage); // Use open-loop control for drive

        private final SwerveRequest.SwerveDriveBrake brake = new SwerveRequest.SwerveDriveBrake();

        private final DriveTelemetry telemetry = new DriveTelemetry(MaxSpeed);

        public final CommandSwerveDrivetrain drivetrain = TunerConstants.getDrivetrain();
        private SOTMCalculator sotmCalc = new SOTMCalculator(drivetrain::getPose2d, drivetrain::getFieldSpeeds,
                        shooterSquared::getShooterAngle, shooterSquared::getCurrentShooterTable);

        public RobotContainer() {
                initNamedCommands();
                configureBindings();
                autoChooser = AutoBuilder.buildAutoChooser();
                autoChooser.add("Do nothing", drivetrain.runOnce(drivetrain::stop)
                                .andThen(drivetrain.runOnce(drivetrain::seedFieldCentric)));
                autonDelay = new DashboardNumber("Auton Start Wait", 9.0);
                Tunables.publish("Auto Chooser", autoChooser);

        }


        // public void logAutonDelay() {
        //         Telemetry.log("AutonDelay", autonDelay.get());
        // }

        public double goodCommsLeftDelayNumber() {
                return autonDelay.get() - AutonDelayConstants.GOOD_COMMS_LEFT_FIRST_PATH_DURATION.in(Seconds);

        }

        public double getDistToTargetFeet() {
                return isShootingManual ? manualSTDistance.in(Feet)
                                : Meters.of(drivetrain.getDistFromHub()).plus(nudgeShooterDistance).in(Feet);
        }

        public void checkPigeon() {
                pigeonConnected = drivetrain.getPigeon2().isConnected();
        }

        public void updateSOTM() {
                sotmCalc.update();
        }

        private void initNamedCommands() {
                NamedCommands.registerCommand("Turn On Oscillation",
                                Commands.runOnce(() -> drivetrain.startOscillationTimer()));
                NamedCommands.registerCommand("Infeed", infeed.runVbusCommand(.95));
                NamedCommands.registerCommand("Infeed Out Unsafe",
                                Commands.runOnce(() -> infeedRack.runToPos(InfeedRackPositions.OUT)));
                NamedCommands.registerCommand("Infeed Out", infeedRack.runToPosCommand(InfeedRackPositions.OUT));
                NamedCommands.registerCommand("Infeed In", infeedRack.runToPosCommand(InfeedRackPositions.IN));
                // NamedCommands.registerCommand("Crunch", infeedPivot.crunchVbus());
                // NamedCommands.registerCommand("Deploy Infeed", Commands.none());
                // NamedCommands.registerCommand("Deploy Infeed",
                // infeedPivot.runToPosCommand(InfeedRackPositions.OUT));
                NamedCommands.registerCommand("Stop Infeed", infeed.runVbusCommand(0));
                // NamedCommands.registerCommand("SOTM", pewPewAngleCommand(() ->
                // sotmCalc.getCurrentBestSOTMSolution().relativePos().getNorm(), () ->
                // sotmCalc.getCurrentBestSOTMSolution().relativePos().));
                NamedCommands.registerCommand("Shoot Align",
                                Commands.defer(() -> alignShootAdjustable(drivetrain::getDistFromHub)
                                                .alongWith(Commands.waitSeconds(.05)
                                                                .andThen(floor.runVbusCommand(.95, .85, .95, .95)))
                                                .alongWith(Commands.run(() -> {
                                                })).raceWith(
                                                                Commands.waitSeconds(CRUNCH_DELAY.in(Seconds))
                                                                                .andThen(infeedRack.crunchVbus())),
                                                Set.of(drivetrain, shooterSquared.getShooter(true),
                                                                shooterSquared.getShooter(false), floor,
                                                                infeedRack)));
                NamedCommands.registerCommand("Shoot Align Special",
                                Commands.defer(() -> alignShootAdjustable(drivetrain::getDistFromHub)
                                                .alongWith(Commands.waitSeconds(.05)
                                                                .andThen(floor.runVbusCommand(.95, .85, .95, .95)))
                                                .alongWith(Commands.run(() -> {
                                                })).raceWith(
                                                                Commands.waitSeconds(.767)
                                                                                .andThen(infeedRack.crunchVbus())),
                                                Set.of(drivetrain, shooterSquared.getShooter(true),
                                                                shooterSquared.getShooter(false), floor,
                                                                infeedRack)));
                NamedCommands.registerCommand("Wait Forever", Commands.run(() -> {
                }));
                NamedCommands.registerCommand("Delay Start Good Comms Left", Commands.defer(
                                () -> Commands.waitSeconds(
                                                autonDelay.get() - AutonDelayConstants.GOOD_COMMS_LEFT_FIRST_PATH_DURATION
                                                                .in(Seconds)),
                                Set.of()));
                NamedCommands.registerCommand("Delay Start Good Comms Right", Commands.defer(
                                () -> Commands.waitSeconds(
                                                autonDelay.get() - AutonDelayConstants.GOOD_COMMS_RIGHT_FIRST_PATH_DURATION
                                                                .in(Seconds)),
                                Set.of()));
                NamedCommands.registerCommand("Delay Start Good Boy Left", Commands.defer(
                                () -> Commands.waitSeconds(
                                                autonDelay.get() - AutonDelayConstants.GOOD_BOY_LEFT_FIRST_PATH_DURATION
                                                                .in(Seconds)),
                                Set.of()));
                NamedCommands.registerCommand("Delay Start Good Boy Right", Commands.defer(
                                () -> Commands.waitSeconds(
                                                autonDelay.get() - AutonDelayConstants.GOOD_BOY_RIGHT_FIRST_PATH_DURATION
                                                                .in(Seconds)),
                                Set.of()));
                NamedCommands.registerCommand("Delay Start Really Good Comms", Commands.defer(
                                () -> Commands.waitSeconds(
                                                autonDelay.get() - AutonDelayConstants.REALLY_GOOD_COMMS_FIRST_PATH_DURATION
                                                                .in(Seconds)),
                                Set.of()));
                NamedCommands.registerCommand("Delayed Start Bump", Commands.waitSeconds(7));
                NamedCommands.registerCommand("Delayed Start Bump Right", Commands.waitSeconds(5));
                NamedCommands.registerCommand("Wait Empty Shooter", Commands.waitSeconds(2.25));
                // NamedCommands.registerCommand("Wait Empty Shooter Second Shot ",
                // Commands.waitSeconds(3.5));

                NamedCommands.registerCommand("Wait Empty Preload", Commands.waitSeconds(3));
                NamedCommands.registerCommand("Shooter Off",
                                (shooterSquared.shootCommand(-.25, -.25,
                                                -.25).alongWith(floor.runVbusCommand(0, 0, 0, 0))
                                                .alongWith(infeedRack.deCrunchVbus()))
                                                .andThen(Commands.waitSeconds(.402867))
                                                .andThen(shooterSquared.offCommand()
                                                                .alongWith(floor.runVbusCommand(0, 0,
                                                                                0, 0))
                                                                .alongWith(infeedRack.deCrunchVbus())));
                // NamedCommands.registerCommand("Climb PID",
                // drivetrain.translateToPositionWithPID(Constants.getClimbInPose()));
                NamedCommands.registerCommand("Single Tag OFF", Commands.runOnce(() -> setTrustSingleTag(false)));
                NamedCommands.registerCommand("Single Tag ON", Commands.runOnce(() -> setTrustSingleTag(true)));
                NamedCommands.registerCommand("Vision OFF", Commands.runOnce(() -> setSTDDevs(STD_DEVS_XY_BAD)));
                NamedCommands.registerCommand("Vision ON", Commands.runOnce(() -> setSTDDevs(STD_DEVS_XY_GOOD)));

        }

        private double scaleDrivetrainSpeed(double input) {
                if (baseSpeed.shouldScale()) {
                        return input * MaxSpeed
                                        * (baseSpeed.speed + ((1 - baseSpeed.speed)
                                                        * driverController.getRightTrigger()));
                }
                return input * MaxSpeed * baseSpeed.speed;
        }

        public double scaleDrivetrainRotSpeed(double input) {
                if (baseSpeed.shouldScale()) {
                        return input * MaxAngularRate
                                        * (baseSpeed.speed + ((1 - baseSpeed.speed)
                                                        * driverController.getRightTrigger()));
                }
                return input * MaxAngularRate * baseSpeed.speed;
        }

        public void captureRewinds(double secs) {
                ll4v.saveReplay(secs);
                ll4iv.saveReplay(secs);
                ll4vi.saveReplay(secs);
        }

        public void periodicSetIMUs(boolean on) {
                VisionUtil.setLLIMUModes(on);
        }

        public void turnOnIfGood() {
                // if (/* ! */VisionUtil.requestingSeed) {
                var allGood = true;
                var rot = drivetrain.getPose2d().getRotation().getDegrees();
                for (var ll : VisionUtil.poseSources.keySet()) {
                        var good = (Math.abs(MiscUtils.modWrapNegative(rot, 360)
                                        - MiscUtils.modWrapNegative(ll.getLimelightRobotYaw(), 360)) < 3.5);
                        allGood = allGood && good;
                        ll.setIMUMode(good);
                }
                SignalLogger.writeBoolean("Limelights/AllZerosGood", allGood);
                if (allGood) {
                        VisionUtil.requestingSeed = false;
                } else {
                        VisionUtil.requestingSeed = true;
                }
                // }
                // } else {
                // VisionUtil.setLLIMUModes(false);
                // VisionUtil.requestingSeed = true;
                // }
        }

        public void setTrustSingleTag(boolean trustIt) {
                ll4iv.setTrustSingleTag(trustIt);
                ll4v.setTrustSingleTag(trustIt);
                ll4vi.setTrustSingleTag(trustIt);
        }

        public void setSTDDevs(double xyDevs) {
                stddevs = VecBuilder.fill(xyDevs, xyDevs, Double.MAX_VALUE);
        }

        private void configureBindings() {
                // DRIVER CONTROLLER

                drivetrain.setDefaultCommand(
                                drivetrain.applyRequest(() -> drive
                                                .withVelocityX(scaleDrivetrainSpeed(-driverController.getLeftY()))
                                                .withVelocityY(scaleDrivetrainSpeed(-driverController.getLeftX()))
                                                .withRotationalRate(
                                                                scaleDrivetrainRotSpeed(
                                                                                -driverController.getRightX()))));

                driverController.leftBumper()
                                .onTrue(Commands.either(infeedRack.runToPosCommand(InfeedRackPositions.OUT),
                                                infeedRack.runToPosCommand(InfeedRackPositions.IN),
                                                infeedRack.needGoOut()));

                driverController.leftTrigger().onTrue(infeed.runVbusCommand(0.95)).onFalse(infeed.runVbusCommand(0));
                driverController.rightBumper().onTrue(Commands.runOnce(() -> baseSpeed = DTBaseSpeed.SLOW))
                                .onFalse(Commands.runOnce(() -> baseSpeed = DTBaseSpeed.NORMAL));
                driverController.b()
                                .onTrue(infeed.runVbusCommand(-.8).alongWith(floor.runVbusCommand(-.3, -.3, -.3, -.3)))
                                .onFalse(infeed.runVbusCommand(0).alongWith(floor.runVbusCommand(0, 0, 0, 0)));
                driverController.menu().onTrue(drivetrain.runOnce(drivetrain::seedFieldCentric));
                driverController.y().onTrue(infeedRack.runToPosCommand(InfeedRackPositions.OUT));
                // driverController.povDown().onTrue(rollBackCommand(Seconds.of(.5)));
                driverController.a().onTrue(floor.runVbusCommand(0.90, .95, .95, .95))
                                .onFalse(floor.runVbusCommand(0, 0, 0, 0));
                driverController.dpadDown().onTrue(rollBackCommand(Seconds.of(.402867)));

                // driverController.x()
                // .whileTrue(shootRampCommand())
                // .onFalse(
                // rollBackCommand(Seconds.of(.402867)).alongWith(hood.runDownCommand()));
                // OPERATOR
                // CONTROLER////////////////////////////////////////////////////////////////////////////////

                /*
                 * Buttons in USE:
                 * BUMPERS: Crunch in and out
                 * TRIGGERS: Nudge Angle for Shoot Command
                 * POV LEFT & RIGHT: Shuttle Side Change
                 * POV UP & DOWN: Nudge Shot Distance
                 * 
                 * X: Shoot
                 * Y: Shuttle
                 * 
                 * 
                 * RIGHT / LEFT STICK DOWN: Reset stuff
                 * BACK: Reset Rack
                 */

                operatorController.x().whileTrue(isSOTM ? shootCommandSOTM() : shootCommand())
                                .onFalse(
                                                rollBackCommand(Seconds.of(.402867)).alongWith(hood.runDownCommand()));
                // operatorController.x().onTrue(shooterSquared.shootCommand(.95, .95, .95))
                // .onFalse(shooterSquared.shootCommand(0, 0, 0));
                operatorController.y().whileTrue(shuttleCommand().finallyDo(() -> {
                        CommandScheduler.getInstance().cancel(hood.getCurrentCommand());
                        hood.runDown();
                })).onFalse(Commands.runOnce(() -> CommandScheduler.getInstance().cancel(hood.getCurrentCommand()))
                                .andThen(hood.runDownCommand()));

                operatorController.leftBumper().onTrue(
                                Commands.runOnce(() -> drivetrain.adjustAdjustableAngle(Rotation2d.fromDegrees(3))));
                operatorController.rightBumper().onTrue(
                                Commands.runOnce(() -> drivetrain.adjustAdjustableAngle(Rotation2d.fromDegrees(-3))));

                operatorController.leftTrigger().onTrue(infeedRack.runVbusCommand(-InfeedRack.CRUNCH_VBUS))
                                .onFalse(infeedRack.runVbusCommand(0));
                operatorController.rightTrigger().onTrue(infeedRack.runVbusCommand(InfeedRack.CRUNCH_VBUS))
                                .onFalse(infeedRack.runVbusCommand(0));

                operatorController.dpadUp().onTrue(
                                Commands.runOnce(() -> nudgeShooterDistanceFeet(.5))
                                                .ignoringDisable(true));
                operatorController.dpadDown()
                                .onTrue(Commands.runOnce(() -> nudgeShooterDistanceFeet(-.5))
                                                .ignoringDisable(true));

                operatorController.dpadLeft().onTrue(Commands.runOnce(
                                () -> shooterSquared.setShuttleMode(
                                                shooterSquared.getShuttleMode().getDeltaNextEnumSequenceValue(-1)))
                                .ignoringDisable(true));
                operatorController.dpadRight().onTrue(Commands.runOnce(
                                () -> shooterSquared.setShuttleMode(
                                                shooterSquared.getShuttleMode().getDeltaNextEnumSequenceValue(1)))
                                .ignoringDisable(true));

                operatorController.leftStick()
                                .onTrue(Commands.runOnce(() -> resetNudgeShooterDistance()).ignoringDisable(true));
                operatorController.rightStick().onTrue(Commands.runOnce(() -> drivetrain.resetAdjustableAngle()));

                operatorController.view().onTrue(Commands.runOnce(() -> isShootingManual = !isShootingManual)
                                .ignoringDisable(true));

                // operatorController.a().onTrue(rollBackCommand(Seconds.of(.402867)));

                operatorController.a().onTrue(Commands.either(Commands.runOnce(drivetrain::stopResetOscillationTimer),
                                Commands.runOnce(drivetrain::startOscillationTimer), drivetrain::isOscillating)
                                .ignoringDisable(true));

                operatorController.b().toggleOnTrue(Commands.startEnd(
                                () -> isSOTM = true,
                                () -> isSOTM = false));

                // EMERGENCY
                // CONTROLLER////////////////////////////////////////////////////////////////////////////////

                /*
                 * Buttons in USE:
                 * BUMPERS: Run Rack In & Out
                 * 
                 * POV UP & DOWN: Manual Shot Distance Nudge
                 * POV LEFT & RIGHT: Nudge Rack Vbus (SMOKE TESTING ONLY)
                 * LEFT STICK UP & DOWN: Nudge Rack Vbus
                 * 
                 * B: Shooter Table Shuffle
                 */

                // emergencyController.x().whileTrue(shootCommand().finallyDo(() -> {
                // CommandScheduler.getInstance().cancel(hood.getCurrentCommand());
                // hood.runDown();
                // })).onFalse(rollBackCommand(Seconds.of(.402867)));

                // Aura Button
                // emergencyController.a().onTrue(Commands.runOnce(() ->
                // captureRewinds(10)).ignoringDisable(true));

                // emergencyController.a().onTrue(Commands.either(Commands.runOnce(drivetrain::stopResetOscillationTimer),
                // Commands.runOnce(drivetrain::startOscillationTimer),
                // drivetrain::isOscillating).ignoringDisable(true));

                emergencyController.a().onTrue(rollBackCommand(Seconds.of(.402867)));

                emergencyController.b()
                                .onTrue(Commands.runOnce(
                                                () -> shooterSquared.setShooterTable(
                                                                shooterSquared.getCurrentShooterTable()
                                                                                .getDeltaNextEnumSequenceValue(1)))
                                                .ignoringDisable(true));

                emergencyController.y().onTrue(hood.zeroCommand());

                emergencyController.dpadUp()
                                .onTrue(Commands.runOnce(() -> nudgeManualFeet(.5)).ignoringDisable(true));
                emergencyController.dpadDown()
                                .onTrue(Commands.runOnce(() -> nudgeManualFeet(-.5)).ignoringDisable(true));
                emergencyController.dpadLeft().onTrue(Commands.runOnce(() -> nudgeVbusRack(-.1)).ignoringDisable(true));
                emergencyController.dpadRight().onTrue(Commands.runOnce(() -> nudgeVbusRack(.1)).ignoringDisable(true));
                emergencyController.leftTrigger()
                                .onTrue(Commands.defer(() -> infeedRack.runVbusEmergencyCommand(-nudgeTargetVbusRack),
                                                Set.of(infeedRack)))
                                .onFalse(infeedRack.runVbusEmergencyCommand(0));
                emergencyController.rightTrigger()
                                .onTrue(Commands.defer(() -> infeedRack.runVbusEmergencyCommand(nudgeTargetVbusRack),
                                                Set.of(infeedRack)))
                                .onFalse(infeedRack.runVbusEmergencyCommand(0));

                emergencyController.axisGreaterThan(Axis.LEFT_Y, .5)
                                .onTrue(Commands.runOnce(() -> infeedRack.changeCrunchVbus(-.05)));
                emergencyController.axisLessThan(Axis.LEFT_Y, -.5)
                                .onTrue(Commands.runOnce(() -> infeedRack.changeCrunchVbus(.05)));

                emergencyController.view().onTrue(infeedRack.reZeroCommand());
                emergencyController.menu().onTrue(shooterSquared.offCommand());

                // TESTING SHOOTER TABLE //
                // emergencyController.y()
                // .onTrue(shooterSquared.shootCommand(Rotations.of(3), RPM.of(6000),
                // RPM.of(6000), .55)
                // .alongWith(floor.runVbusCommand(.5, .5, .5, .5)))
                // .onFalse(shooterSquared.offCommand().alongWith(floor.runVbusCommand(0, 0, 0,
                // 0)));

                // /*
                // * Shooter Table Adjustment
                // * Code
                // */

                emergencyController.x()
                                .onTrue(Commands.defer(
                                                () -> shooterSquared.shootCommand(Rotations.of(hoodManPosRot),
                                                                RPM.of(2500),
                                                                RPM.of(2910),
                                                                0.825),
                                                Set.of(shooterSquared.getShooter(true),
                                                                shooterSquared.getShooter(false))))
                                .onFalse(shooterSquared.offCommand());

                // emergencyController.axisLessThan(Axis.kLeftY.value,
                // -0.5).onTrue(Commands.runOnce(() -> {
                // hoodManPosRot += 0.25;
                // hoodManPosRot = MiscUtils.clamp(hoodManPosRot, 0.25, 7.7);
                // }).ignoringDisable(true));

                // emergencyController.axisGreaterThan(Axis.kLeftY.value,
                // 0.5).onTrue(Commands.runOnce(() -> {
                // hoodManPosRot -= 0.25;
                // hoodManPosRot = MiscUtils.clamp(hoodManPosRot, 0.25, 7.7);
                // }).ignoringDisable(true));

                // emergencyController.rightBumper()
                // .onTrue(Commands.runOnce(() ->
                // shooterSquared.changeShooterSpeedOffset(1)).ignoringDisable(true));

                // emergencyController.leftBumper()
                // .onTrue(Commands.runOnce(() ->
                // shooterSquared.changeShooterSpeedOffset(-1)).ignoringDisable(true));

                // emergencyController.rightTrigger()
                // .onTrue(Commands.runOnce(() ->
                // shooterSquared.changeShooterSpeedOffset(4)).ignoringDisable(true));
                // emergencyController.leftTrigger()
                // .onTrue(Commands.runOnce(() ->
                // shooterSquared.changeShooterSpeedOffset(-4)).ignoringDisable(true));

                // emergencyController.leftStick()
                // .onTrue(Commands.runOnce(() ->
                // shooterSquared.resetShooterSpeedOffset()).ignoringDisable(true));
                // emergencyController.a().onTrue(floor.runVbusCommand(0.85, .95, .95, .95))
                // .onFalse(floor.runVbusCommand(0, 0, 0, 0));

                // emergencyController.povUp().whileTrue(shooterSquared.sysIDTest(true,
                // Direction.kForward, false, ShooterStage.KICKER));
                // emergencyController.povDown().whileTrue(shooterSquared.sysIDTest(true,
                // Direction.kReverse, false, ShooterStage.KICKER));
                // emergencyController.povLeft().whileTrue(shooterSquared.sysIDTest(true,
                // Direction.kForward, true, ShooterStage.KICKER));
                // emergencyController.povRight().whileTrue(shooterSquared.sysIDTest(true,
                // Direction.kReverse, true, ShooterStage.KICKER));
        }

        public void resetTele() {
                if (!needResetAfterAuton)
                        return;
                needResetAfterAuton = false;
                infeed.resetTele();
                infeedRack.resetTele();
                shooterSquared.resetTele();
                floor.resetTele();
        }

        private void addVisionMeasurement(Optional<PoseEstimate> estimate) {
                if (estimate.isPresent()) {
                        drivetrain.addVisionMeasurement(estimate.get().pose, estimate.get().timestampSeconds, stddevs);
                }
        }

        public void addMeasurements() {
                VisionUtil.addMeasurements(this::addVisionMeasurement, drivetrain.getSpeeds(),
                                drivetrain.getPose2d().getRotation());
        }

        public Command addMeasurementsCommand() {
                return VisionUtil.addMeasurementsCommand(this::addVisionMeasurement, drivetrain.getSpeeds(),
                                drivetrain.getPose2d().getRotation());
        }

        public void seedll4IMU() {
                VisionUtil.seedIMUs(drivetrain.getPose2d().getRotation().getDegrees());
        }

        public void logDT() {
                telemetry.telemeterize(drivetrain.getState());
        }

        public void setHoodToZero() {
                hood.setHoodToZero();
        }

        // public Command driveToClimbPose() {
        // return drivetrain.translateToPositionWithPID(Constants.getClimbPose());
        // }

        public double getDistFromSOTM() {
                double targetHub;
                if (sOTMBG.movingHubPose.isPresent()) {
                        targetHub = drivetrain.distFromPose(sOTMBG.movingHubPose.get());
                } else {
                        targetHub = -1;
                }
                return targetHub;
        }

        public double getDistToShuttleFeet() {
                return Units.metersToFeet(
                                shooterSquared.getShuttleMode().isLeft()
                                                ? drivetrain.distFromPose(Constants.getShuttlePoseDepot())
                                                : drivetrain.distFromPose(Constants.getShuttlePoseOutpost()));
        }

        public Command shootCommand() {
                return alignShootAdjustable(() -> Feet.of(getDistToTargetFeet()).in(Meters)).alongWith(
                                Commands.waitUntil(drivetrain.isAtTargetAngle()).raceWith(Commands.waitSeconds(.5))
                                                .andThen(floor.runVbusCommand(.9, .85, .95, .95)
                                                                .alongWith(new ScheduleCommand(
                                                                                infeed.runVbusCommand(0.95)))
                                                                .alongWith(Commands
                                                                                .waitSeconds(CRUNCH_DELAY.in(Seconds))))
                                                .andThen(infeedRack.crunchVbus()))

                                .finallyDo(() -> {
                                        resetNudgeShooterDistance();
                                        drivetrain.resetAdjustableAngle();
                                        CommandScheduler.getInstance()
                                                        .schedule(floor.runVbusCommand(0, 0, 0, 0).alongWith(
                                                                        infeed.runVbusCommand(0), hood.runDownCommand(),
                                                                        infeedRack.runToPosCommand(
                                                                                        InfeedRackPositions.OUT)),
                                                                        shooterSquared.offCommand());
                                });
        }

        public Command shootCommandSOTM() {
                BooleanSupplier isValidShot = () -> getDistFromSOTM() >= 0;
                return pewpewpewpewpewpewFastCommand(() -> getDistFromSOTM(),
                                () -> sOTMBG.movingHubPose.map(Pose2d::getRotation)
                                                .orElseGet(() -> sOTMBG.getRegularHubAngle()))
                                .alongWith(
                                                Commands.waitUntil(drivetrain.isAtTargetAngle())
                                                                .raceWith(Commands.waitSeconds(.5))
                                                                .andThen(Commands.waitUntil(isValidShot))
                                                                .andThen(Commands
                                                                                .either((floor
                                                                                                .runVbusCommand(.9, .85,
                                                                                                                .95,
                                                                                                                .95)
                                                                                                .alongWith(new ScheduleCommand(
                                                                                                                infeed.runVbusCommand(
                                                                                                                                0.95)))
                                                                                                .alongWith(Commands
                                                                                                                .waitSeconds(CRUNCH_DELAY
                                                                                                                                .in(Seconds)))),
                                                                                                floor.runVbusCommand(0,
                                                                                                                0, 0,
                                                                                                                0),
                                                                                                isValidShot))
                                                                .until(() -> !isValidShot.getAsBoolean())
                                                                .repeatedly()

                                                                .andThen(infeedRack.crunchVbus()))
                                .finallyDo(() -> {
                                        resetNudgeShooterDistance();
                                        drivetrain.resetAdjustableAngle();
                                        CommandScheduler.getInstance()
                                                        .schedule(floor.runVbusCommand(0, 0, 0, 0)
                                                                        .alongWith(
                                                                                        infeed.runVbusCommand(0),
                                                                                        hood.runDownCommand(),
                                                                                        infeedRack.runToPosCommand(
                                                                                                        InfeedRackPositions.OUT)),
                                                                        shooterSquared.offCommand());
                                });
        }

        public Command shootRampCommand() {
                return alignShootAdjustableRamp(() -> Feet.of(getDistToTargetFeet()).in(Meters), .95).alongWith(
                                Commands.waitUntil(drivetrain.isAtTargetAngle()).raceWith(Commands.waitSeconds(.5))
                                                .andThen(floor.runVbusCommand(.9, .85, .95, .95)
                                                                .alongWith(new ScheduleCommand(
                                                                                infeed.runVbusCommand(.95)))
                                                                .alongWith(Commands.waitSeconds(.9)))
                                                .andThen(infeedRack.crunchVbus()))

                                .finallyDo(() -> {
                                        CommandScheduler.getInstance()
                                                        .schedule(floor.runVbusCommand(0, 0, 0, 0).alongWith(
                                                                        infeed.runVbusCommand(0), hood.runDownCommand(),
                                                                        infeedRack.runToPosCommand(
                                                                                        InfeedRackPositions.OUT)),
                                                                        shooterSquared.offCommand());
                                });
        }

        public Command shuttleCommand() {
                return pewPewAngleCommand(
                                () -> {
                                        if (shooterSquared.getShuttleMode() == ShuttleMode.FAR)
                                                return Feet.of(80).in(Meters);
                                        var dtPose = drivetrain.getPose2d();
                                        return dtPose.getTranslation()
                                                        .minus(Constants.getShuttlePose(
                                                                        shooterSquared.getShuttleMode().isLeft())
                                                                        .getTranslation())
                                                        .getNorm();
                                },
                                () -> ShooterTable.ST_SHUTTLE,
                                () -> {
                                        if (shooterSquared.getShuttleMode() == ShuttleMode.FAR)
                                                return Rotation2d.ZERO;
                                        var dtPose = drivetrain.getPose2d();
                                        return dtPose.getTranslation()
                                                        .minus(Constants.getShuttlePose(
                                                                        shooterSquared.getShuttleMode().isLeft())
                                                                        .getTranslation())
                                                        .getAngle().orElse(Rotation2d.ZERO)
                                                        .plus(MiscUtils.isAllianceBlue() ? Rotation2d.ZERO
                                                                        : Rotation2d.PI);
                                })
                                .alongWith(
                                                Commands.waitUntil(drivetrain.isAtTargetAngle())
                                                                .raceWith(Commands.waitSeconds(.5))
                                                                .andThen(floor.runVbusCommand(.9, .8, .95, .95)
                                                                                .alongWith(new ScheduleCommand(infeed
                                                                                                .runVbusCommand(.95)))
                                                                                .alongWith(Commands.waitSeconds(1)
                                                                                                .andThen(infeedRack
                                                                                                                .crunchVbus()))))
                                .finallyDo(() -> {
                                        CommandScheduler.getInstance()
                                                        .schedule(floor.runVbusCommand(0, 0, 0, 0).alongWith(
                                                                        infeed.runVbusCommand(0),
                                                                        infeedRack.runToPosCommand(
                                                                                        InfeedRackPositions.OUT),
                                                                        shooterSquared.offCommand()));
                                });
        }

        // public Command shootCommandSOTM() {
        // return pewpewpewpewpewpewFastCommand(
        // () -> sotmCalc.getCurrentBestSOTMSolution().relativePos().getNorm(),
        // () ->
        // sotmCalc.getCurrentBestSOTMSolution().relativePos().getAngle()).raceWith(
        // Commands.waitSeconds(.5)
        // .andThen(floor.runVbusCommand(.95, .5, .75, .75)
        // .alongWith(infeed.runVbusCommand(.95)
        // .asProxy())
        // .alongWith(Commands.waitSeconds(.75)
        // .andThen(Commands
        // .waitSeconds(.75)
        // .raceWith(Commands
        // .waitUntil(shooterSquared
        // .shooterSatiated())))
        // .andThen(infeedRack
        // .crunchVbus())
        // .andThen(Commands
        // .waitUntil(shooterSquared
        // .shooterSatiated())))))
        // .andThen(shooterSquared.offCommand().alongWith(drivetrain.applyRequest(() ->
        // brake)))
        // .finallyDo(() -> {
        // CommandScheduler.getInstance()
        // .schedule(floor.runVbusCommand(0, 0, 0, 0).alongWith(
        // infeed.runVbusCommand(0),
        // shooterSquared.offCommand(),
        // infeedRack.runToPosCommand(
        // InfeedRackPositions.OUT)));
        // });
        // }

        // public Command pewPewAutonCommand(DoubleSupplier dist) {
        // return shooterSquared.shootCommand(dist,
        // shooterSquared::getCurrentShooterTable)
        // .alongWith(drivetrain.aimToTargetCommandBrake(() -> 0, () -> 0));
        // }

        public Command alignShootAdjustable(DoubleSupplier dist) {
                return shooterSquared.shootCommand(dist, shooterSquared::getCurrentShooterTable).repeatedly()
                                .alongWith(drivetrain.aimToTargetCommandBrakeAjustable(() -> 0, () -> 0).repeatedly());
        }

        public Command alignShootAdjustableRamp(DoubleSupplier dist, double vbusK) {
                return shooterSquared.shootCommand(dist, shooterSquared::getCurrentShooterTable, vbusK).repeatedly()
                                .alongWith(drivetrain.aimToTargetCommandBrakeAjustable(() -> 0, () -> 0).repeatedly());
        }

        public Command pewPewAngleCommand(DoubleSupplier dist, Supplier<ShooterTable> table,
                        Supplier<Rotation2d> angle) {
                return shooterSquared.shootCommand(dist, table).repeatedly()
                                .alongWith(drivetrain
                                                .aimToTargetCommandBrakeAjustable(
                                                                () -> scaleDrivetrainSpeed(
                                                                                -driverController.getLeftY()),
                                                                () -> scaleDrivetrainSpeed(
                                                                                -driverController.getLeftX()),
                                                                angle)
                                                .repeatedly());
        }

        public Command pewpewpewpewpewpewFastCommand(DoubleSupplier dist, Supplier<Rotation2d> angle) {
                return shooterSquared.shootCommand(dist, shooterSquared::getCurrentShooterTable).repeatedly()
                                .alongWith(drivetrain.aimToTargetCommand(
                                                () -> scaleDrivetrainSpeed(-driverController.getLeftY()),
                                                () -> scaleDrivetrainSpeed(-driverController.getLeftX()), angle));
        }

        public double getMatchTime() {
                return MatchState.getMatchTime();
        }

        public double dashboardDistFromHub() {
                return Units.metersToFeet(drivetrain.getDistFromHub());
        }

        public void nudgeManualFeet(double delta) {
                manualSTDistance = manualSTDistance.plus(Feet.of(delta));
        }

        public void resetManualFeet() {
                manualSTDistance = Feet.of(9);
        }

        public void nudgeShooterDistanceFeet(double delta) {
                nudgeShooterDistance = nudgeShooterDistance.plus(Feet.of(delta));
        }

        public void resetNudgeShooterDistance() {
                nudgeShooterDistance = Feet.of(0);
        }

        public String getShuttleDirection() {
                return shooterSquared.getShuttleMode().isLeft() ? "LEFT" : "RIGHT";
        }

        public void nudgeVbusRack(double delta) {
                nudgeTargetVbusRack += delta;
        }

        public Command rollBackCommand(Time seconds) {
                return shooterSquared.shootCommand(-.25, -.25, -.25)
                                .alongWith(floor.runVbusCommand(0, -.25, -.25, -.25))
                                .andThen(Commands.waitTime(seconds))
                                .andThen(shooterSquared.offCommand().alongWith(floor.runVbusCommand(0, 0, 0, 0)));
        }

        public Command getAutonomousCommand() {
                needResetAfterAuton = true; // extra assurance
                return autoChooser.getSelected().alongWith(Commands.runOnce(() -> needResetAfterAuton = true),
                                new ScheduleCommand(hood.zeroCommand()));
        }
}
