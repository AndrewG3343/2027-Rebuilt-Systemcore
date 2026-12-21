
package frc.robot.util;

// https://github.com/Mechanical-Advantage/RobotCode2024/blob/main/src/main/java/org/littletonrobotics/frc2024/util/VirtualSubsystem.java

import java.util.ArrayList;
import java.util.List;

public abstract class SudoSubsystem {
    public static List<SudoSubsystem> subsystems = new ArrayList<>();

    public SudoSubsystem() {
        subsystems.add(this);
    }

    public static void periodicAll() {
        for (var subsystem : subsystems)
            subsystem.periodic();
    }

    public static void robotPeriodicAll() {
        for (var subsystem : subsystems)
            subsystem.robotPeriodic();
    }

    /**
     * Runs while robot is enabled
     */
    public abstract void periodic();

    /**
     * Always runs
     */
    public abstract void robotPeriodic();
}