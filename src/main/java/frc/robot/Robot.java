// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.Seconds;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.HootTelemetryBackend;
import com.ctre.phoenix6.SignalLogger;
import com.pathplanner.lib.commands.FollowPathCommand;

import org.wpilib.epilogue.Epilogue;
import org.wpilib.epilogue.Logged;
import org.wpilib.backend.NetworkTablesTelemetryBackend;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.telemetry.MultiTelemetryBackend;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.epilogue.logging.errors.ErrorHandler;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.system.RobotController;
import org.wpilib.framework.TimedRobot;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import frc.robot.util.SOTMBetterThanGabe;
import frc.robot.util.SudoSubsystem;
import frc.robot.util.VisionUtil;

@Logged
public class Robot extends TimedRobot {
    private Command autonomousCommand;
    private Command warmupCommand;
    private boolean hasEnabled = false;

    private final RobotContainer robotContainer;
    private SOTMBetterThanGabe sOTMB;

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
            .withTimestampReplay()
            .withJoystickReplay();

    public Robot() {
        robotContainer = new RobotContainer();
        sOTMB = new SOTMBetterThanGabe(robotContainer.shooterSquared);
        // addPeriodic(robotContainer::updateSOTM,
        // Constants.ShooterConstants.SOTM_PERIOD);
        // addPeriodic(robotContainer::seedll4IMU,
        // LimelightConstants.LIMELIGHT_PERIODIC);
        // addPeriodic(robotContainer::addMeasurements,
        // LimelightConstants.LIMELIGHT_PERIODIC);
        addPeriodic(() -> sOTMB.update(), .01);
    }

    public void robotInit() {
        SignalLogger.setPath("/media/sda1/logs");
        SignalLogger.enableAutoLogging(false);
        CommandScheduler.getInstance().schedule(warmupCommand = FollowPathCommand.warmupCommand());
        Epilogue.configure(config -> {
            config.loggingPeriod = Seconds.of(0.04);
            config.table = new TelemetryTable(new MultiTelemetryBackend(
                    new HootTelemetryBackend(),
                    new NetworkTablesTelemetryBackend(NetworkTableInstance.getDefault(), "/Telemetry")));
            if (isSimulation()) {
                config.errorHandler = ErrorHandler.printErrorMessages();
            }

            config.root = "Robot";

            config.minimumImportance = Logged.Importance.DEBUG;
        });

        Epilogue.bind(this);
        robotContainer.setHoodToZero();
        robotContainer.setTrustSingleTag(true);
        SignalLogger.start();
    }

    @Override
    public void robotPeriodic() {
        var start = RobotController.getTime();
        SignalLogger.writeDouble("Battey Voltage", RobotController.getBatteryVoltage());
        SignalLogger.writeDouble("Robot/CANBusUtilization", RobotController.getCANStatus(CANPort.CAN_S0).percentBusUtilization);
        if (RobotState.isEnabled()) {
            SudoSubsystem.periodicAll();
        }

        CommandScheduler.getInstance().run();
        robotContainer.logDT();
        // logs the dashboard auton start delay (see RobotContainer.logAutonDelay)
        // robotContainer.logAutonDelay();
        VisionUtil.logRequestingSeed();
        robotContainer.checkPigeon();
        robotContainer.seedll4IMU();
        robotContainer.addMeasurements();
        var post = RobotController.getTime();
        SignalLogger.writeDouble("Robot/RobotPeriodicμS", post - start);
    }

    @Override
    public void disabledInit() {
        if (hasEnabled)
            SignalLogger.stop();
        robotContainer.periodicSetIMUs(false);
    }

    @Override
    public void disabledPeriodic() {
    }

    @Override
    public void disabledExit() {
        if (hasEnabled)
            SignalLogger.start();
    }

    @Override
    public void autonomousInit() {
        if (warmupCommand != null)
            warmupCommand.cancel();
        hasEnabled = true;
        robotContainer.periodicSetIMUs(true);
        CommandScheduler.getInstance().schedule(autonomousCommand = robotContainer.getAutonomousCommand());
    }

    @Override
    public void autonomousPeriodic() {
        robotContainer.turnOnIfGood();
    }

    @Override
    public void autonomousExit() {
        if (RobotState.isFMSAttached())
            robotContainer.captureRewinds(20);
    }

    @Override
    public void teleopInit() {
        hasEnabled = true;
        robotContainer.periodicSetIMUs(true);
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().cancel(autonomousCommand);
        }
        robotContainer.resetTele();
        robotContainer.setSTDDevs(RobotContainer.STD_DEVS_XY_GOOD);
    }

    @Override
    public void teleopPeriodic() {
        robotContainer.turnOnIfGood();
    }

    @Override
    public void teleopExit() {
        if (RobotState.isFMSAttached()) {
            robotContainer.captureRewinds(140);
        }
    }

    @Override
    public void utilityInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void utilityPeriodic() {
    }

    @Override
    public void utilityExit() {
    }

    @Override
    public void simulationPeriodic() {
    }
}
