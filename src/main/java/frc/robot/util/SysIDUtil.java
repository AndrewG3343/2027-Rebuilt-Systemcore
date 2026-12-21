package frc.robot.util;

import java.util.Map;
import java.util.Optional;
import java.util.function.DoubleConsumer;

import com.ctre.phoenix6.SignalLogger;

import org.wpilib.sysid.SysIdRoutineLog.State;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.Subsystem;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;

public class SysIDUtil {

    public static void logSysIdState(State state) {
        logSysIdState(state, "");
    }

    public static void logSysIdState(State state, String prefix) {
        SignalLogger.writeString(prefix + (prefix.isEmpty() ? "" : "-") + "test-mode", state.toString());
    }

    public static SysIdRoutine.Config defaultConfig() {
        return new SysIdRoutine.Config(null, null, null, SysIDUtil::logSysIdState);
    }

    public static SysIdRoutine.Config defaultConfig(String name) {
        return new SysIdRoutine.Config(null, null, null, s -> SysIDUtil.logSysIdState(s, name));
    }

    public static Command getSysIDAuton(Map<Boolean, Map<Direction, Command>> sysIDCommands, Command stopCommand, double staticSecs, double intermediateSecs, double dynamicSecs, int numTests) {
        return Commands.none();
        // return CommandsUtil.repeatCommands(numTests,
        //     sysIDCommands.get(false).get(Direction.kForward),
        //     Commands.waitSeconds(staticSecs),
        //     new WrappedCommand(stopCommand),
        //     Commands.waitSeconds(intermediateSecs),
        //     sysIDCommands.get(false).get(Direction.kReverse),
        //     Commands.waitSeconds(staticSecs),
        //     new WrappedCommand(stopCommand),
        //     Commands.waitSeconds(intermediateSecs)
        // ).andThen(
        //     CommandsUtil.repeatCommands(numTests,
        //         sysIDCommands.get(true).get(Direction.kForward),
        //         Commands.waitSeconds(dynamicSecs),
        //         new WrappedCommand(stopCommand),
        //         Commands.waitSeconds(intermediateSecs),
        //         sysIDCommands.get(true).get(Direction.kReverse),
        //         Commands.waitSeconds(dynamicSecs),
        //         new WrappedCommand(stopCommand),
        //         Commands.waitSeconds(intermediateSecs)
        //     )
        // );
    }

    public static Command generateSysIDAuton(Optional<SysIdRoutine.Config> config, DoubleConsumer drive, Command stopCommand, double staticSecs, double intermediateSecs, double dynamicSecs, int numTests, Subsystem subsystem) {
        return getSysIDAuton(generateTests(config, drive, subsystem), stopCommand, staticSecs, intermediateSecs, dynamicSecs, numTests);
    }

    /**
     * Boolean value: dynamic (true) or quasistatic (false)
     */
    public static Map<Boolean, Map<Direction, Command>> generateTests(Optional<SysIdRoutine.Config> config, DoubleConsumer drive,
            Subsystem subsystem) {
        if (config.isEmpty()) {
            config = Optional.of(defaultConfig(subsystem.getName()));
        }
        var mech = new SysIdRoutine.Mechanism(v -> drive.accept(v.magnitude()), null, subsystem);
        var sys = new SysIdRoutine(config.get(), mech);
        return Map.of(
                true, Map.of(Direction.FORWARD, sys.dynamic(Direction.FORWARD), Direction.REVERSE,
                        sys.dynamic(Direction.REVERSE)),
                false, Map.of(Direction.FORWARD, sys.quasistatic(Direction.FORWARD), Direction.REVERSE,
                        sys.quasistatic(Direction.REVERSE)));
    }
}