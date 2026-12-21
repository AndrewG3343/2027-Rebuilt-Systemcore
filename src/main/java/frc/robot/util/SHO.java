package frc.robot.util;

import static org.wpilib.units.Units.Hertz;
import static org.wpilib.units.Units.Second;
import static org.wpilib.units.Units.Seconds;

import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.Frequency;
import org.wpilib.units.measure.Time;

public class SHO {
    private Frequency frequency;
    private Angle magnitude;

    public SHO(Frequency frequency, Angle magnitude) {
        this.frequency = frequency;
        this.magnitude = magnitude;
    }

    public Frequency getFrequency() {
        return frequency;
    }

    public void setFrequency(Frequency frequency) {
        this.frequency = frequency;
    }


    public Angle getMagnitude() {
        return magnitude;
    }

    public void setMagnitude(Angle magnitude) {
        this.magnitude = magnitude;
    }

    public Angle calculate(Time currentTime) {
        return magnitude.times(Math.sin(Math.PI * 2 * frequency.in(Hertz) * currentTime.in(Second)));
    }

    public Angle calculate(double currentTime) {
        return calculate(Seconds.of(currentTime));
    }


    

    // var occOffset = oscillatingTimer.isRunning() ? Rotation2d.fromDegrees(MAGNITUDE_DEGREEES
    //         * Math.sin(Math.PI * 2 * FREQUENCY_HURTZ * oscillatingTimer.get())) : Rotation2d.kZero;

}
