package frc.robot.util;

import java.text.DecimalFormat;

import org.wpilib.units.Measure;
import org.wpilib.units.Unit;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.Alliance;

public class MiscUtils {
    public static boolean isAllianceBlue() {
        return MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.BLUE;
    }

    public static String roundToPlace(double x, int place) {
        String s = "";
        for (var i = 0; i < place; i++) s += "0";
        DecimalFormat df = new DecimalFormat("0." + s);
        if (df.format(x).equals("-0." + s)) return "0." + s;
        return df.format(x);
    }

    public static String roundToPlaceFixedUnit(double x, int place, int unit) {
        String s = "", sUnit = "";
        for (var i = 0; i < place; i++) s += "0";
        for (var i = 0; i < unit; i++) sUnit += "0";
        DecimalFormat df = new DecimalFormat(sUnit + "." + s);
        if (df.format(x).equals('-' + sUnit + '.' + s)) return "0." + s;
        return df.format(x);
    }

    public static double lerp(double a, double b, double t) {
        return a + (t * (b - a));
    }

    public static <T extends Unit> Measure<T> lerp(Measure<T> a, Measure<T> b, double t) {
        return a.plus(b.minus(a).times(t));
    }

    public static <T extends Number> double clamp(T x, T min, T max) {
        return Math.max(Math.min(max.doubleValue(), x.doubleValue()), min.doubleValue());
    }

    public static double modWrapNegative(double x, double mod) {
        return ((x % mod) + mod) % mod;
    }

    public static int modWrapNegative(int x, int mod) {
        return ((x % mod) + mod) % mod;
    }

    public static <T> boolean arrayContains(T[] arr, T value) {
        for (int i = 0; i < arr.length; i++) {
            if (arr[i] == value) return true;
        }

        return false;
    }

    public static <T> int indexOf(T[] array, T value) {
        for (int i = 0; i < array.length; i++)
            if (array[i].equals(value))
                return i;

        return -1;
    }
}