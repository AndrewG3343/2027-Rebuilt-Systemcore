package frc.robot.util;

import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.WrapperCommand;

public class CommandsUtil {
    public static class WrappedCommand extends WrapperCommand {
        public WrappedCommand(Command command) {
            super(removeComposedChain(command));
        }

        private static Command removeComposedChain(Command c) {
            CommandScheduler.getInstance().removeComposedCommand(c);
            return c;
        } 
    }
    public static class RepeatingNCommand extends Command {
        private int runsLeft;
        private boolean done = false;
        private final Command cmd;
        public RepeatingNCommand(Command cmd, int n) {
            runsLeft = n;
            this.cmd = cmd;
        }

        @Override
        public void initialize() {
            cmd.initialize();
        }

        @Override
        public void execute() {
            if (cmd.isFinished()) {
                runsLeft--;
                if (runsLeft <= 0) {
                    done = true;
                } else {
                    cmd.initialize();
                    cmd.execute();
                }
            } else {
                cmd.execute();
            }
        }

        @Override
        public boolean isFinished() {
            return done;
        }
    }

    public static Command repeatCommands(int n, Command... commands) {
        for (var c : commands) CommandScheduler.getInstance().removeComposedCommand(c);
        return new RepeatingNCommand(new SequentialCommandGroup(commands), n);
    }
}
