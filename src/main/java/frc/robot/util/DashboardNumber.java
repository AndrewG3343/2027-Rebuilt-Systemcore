package frc.robot.util;

import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

public class DashboardNumber {
    private final TunableDouble value;

    public DashboardNumber(String key, double defaultValue) {
        value = Tunables.addDouble(key, defaultValue);
    }

    public DashboardNumber(String key) {
        this(key, 0.0);
    }

    public double get() {
        return value.get();
    }

    public boolean set(double d) {
        value.set(d);
        return true;
    }
}
