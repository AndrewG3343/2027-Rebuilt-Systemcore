package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.ColorFlowAnimation;
import com.ctre.phoenix6.controls.SolidColor;
import com.ctre.phoenix6.hardware.CANdle;
import com.ctre.phoenix6.signals.RGBWColor;

import org.wpilib.epilogue.Logged;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.SequentialCommandGroup;
import org.wpilib.command2.SubsystemBase;

import frc.robot.Constants;
import frc.robot.Constants.LEDConstants;

@Logged
public class LED extends SubsystemBase {
    private final CANdle candle;
    private final SolidColor colorSet;
    private double seconds = 0;
    private double period = Math.PI;

    public enum Color {
        GREEN(0, 254, 0),
        PURPLE(118, 0, 254),
        ORANGE(254, 55, 0),
        WHITE(254, 254, 254),
        RED(254, 0, 0),
        OFF(0, 0, 0);

        private int r;
        private int g;
        private int b;

        private Color(int r, int g, int b) {
            this.r = r;
            this.g = g;
            this.b = b;
        }
    }

    public LED() {
        candle = new CANdle(LEDConstants.CAN_ID, Constants.kCANBus0);
        colorSet = new SolidColor(0, 0);
    }

    public void lightsOneColor(String color, int ledEnd, int start) {
        colorSet.withColor(RGBWColor.fromHex(color).get())
                .withLEDStartIndex(start).withLEDEndIndex(ledEnd)
                .sendRequest(Constants.kCANBus0, (int) candle.getDeviceHash());
    }

    public void turnAllLightsOff() {
        colorSet.withColor(RGBWColor.fromHex("rgba(0, 0, 0, 0)").get())
                .withLEDStartIndex(0).withLEDEndIndex(LEDConstants.ledCount)
                .sendRequest(Constants.kCANBus0, (int) candle.getDeviceHash());
    }

    public Command turnAllLightsOffCommand() {
        return Commands.runOnce(() -> turnAllLightsOff());
    }

    public void turnVariableLightsOff(int ledStartIndex, int ledEndIndex) {
        colorSet.withColor(RGBWColor.fromHex("rgba(0, 0, 0, 0)").get())
                .withLEDStartIndex(ledStartIndex).withLEDEndIndex(ledEndIndex)
                .sendRequest(Constants.kCANBus0, (int) candle.getDeviceHash());
    }

    public void customLightThingySin(int r, int g, int b, double time) {
        double briteness = (0.75 * Math.sin((time * 4) + 0.1)); // varrying light brightness scaling. Goes up and down
                                                                // based on
                                                                // sine wave
        int maxbrightness = 225;

        RGBWColor color = new RGBWColor(r, g, b, (int) (maxbrightness * briteness));

        colorSet.withColor(color)
                .withLEDStartIndex(0).withLEDEndIndex(LEDConstants.ledCount)
                .sendRequest(Constants.kCANBus0, (int) candle.getDeviceHash());
    }

    public void customLightThingyCos(int r, int g, int b, double time) {
        double briteness = (0.75 * Math.cos((time * 4))); // varrying light brightness scaling. Goes up and down based
                                                          // on
                                                          // cosine wave
        int maxbrightness = 225;

        RGBWColor color = new RGBWColor(r, g, b, (int) (maxbrightness * briteness));

        colorSet.withColor(color)
                .withLEDStartIndex(0).withLEDEndIndex(LEDConstants.ledCount)
                .sendRequest(Constants.kCANBus0, (int) candle.getDeviceHash());
    }

    public void beginningOfStartUp(double time, double period) {
        double briteness = Math.max(0, (-0.5 * Math.cos((time * period)) + 0.5)); // varrying light brightness scaling.
                                                                                  // Goes up
        // and down based on cosine function
        int maxbrightness = 225;

        RGBWColor color = new RGBWColor(Color.PURPLE.r, Color.PURPLE.g, Color.PURPLE.b,
                (int) (maxbrightness * briteness));

        colorSet.withColor(color)
                .withLEDStartIndex(0).withLEDEndIndex(LEDConstants.ledCount)
                .sendRequest(Constants.kCANBus0  , (int) candle.getDeviceHash());
    }

    public Command beginnningOfStartUpCommand(double time, double period) {
        return Commands.runOnce(() -> beginningOfStartUp(time, period));
    }

    @Override
    public void periodic() {
        seconds++;
        period = period + 0.01;
        beginningOfStartUp(seconds / 50.0, period);
        customLightThingySin(Color.ORANGE.r, Color.ORANGE.g, Color.ORANGE.b, seconds / 50.0);
    }

    public Command startUpSequence() {
        return runOnce(() -> beginnningOfStartUpCommand(seconds, period)
                .until(() -> period < (5.1 * (Math.PI)))
                .andThen(turnAllLightsOffCommand()
                        .withTimeout(2)
                        .andThen(Commands.runOnce(() -> candle.setControl(new ColorFlowAnimation(0,
                                LEDConstants.ledCount)
                                .withColor(new RGBWColor(Color.PURPLE.r, Color.PURPLE.g, Color.PURPLE.b, 255)))))
                        .withTimeout(2)
                        .andThen(altFlashAnimation())
                        .repeatedly()
                        .withTimeout(8))
                .andThen(() -> customLightThingySin(Color.ORANGE.r, Color.ORANGE.g, Color.ORANGE.b, seconds)));
    }

    public SequentialCommandGroup altFlashAnimation() {
        return new SequentialCommandGroup(
                new InstantCommand(() -> turnAllLightsOff())
                        .withTimeout(2)
                        .andThen(Commands.runOnce(
                                () -> lightsOneColor("#8e28e8ff", LEDConstants.ledCount / 6, 0))
                                .alongWith(Commands.runOnce(
                                        () -> lightsOneColor("#8e28e8ff", LEDConstants.ledCount / 2,
                                                (LEDConstants.ledCount / 3) + 1)))
                                .alongWith(Commands.runOnce(
                                        () -> lightsOneColor("#8e28e8ff",
                                                (int) (LEDConstants.ledCount / 1.2),
                                                (int) ((LEDConstants.ledCount / 1.5) + 1))))
                                .withTimeout(0.5))
                        .andThen(Commands.runOnce(() -> turnAllLightsOff())
                                .withTimeout(0.1)
                                .andThen(Commands.runOnce(
                                        () -> lightsOneColor("#fc7e00ff", LEDConstants.ledCount / 3,
                                                (LEDConstants.ledCount / 6) + 1))
                                        .alongWith(Commands.runOnce(
                                                () -> lightsOneColor("#fc7e00ff", (int) (LEDConstants.ledCount / 1.5),
                                                        (LEDConstants.ledCount / 2) + 1)))
                                        .alongWith(Commands.runOnce(
                                                () -> lightsOneColor("#fc7e00ff", LEDConstants.ledCount,
                                                        (int) (LEDConstants.ledCount / 1.2) + 1)))
                                        .withTimeout(0.5))));
    }
}
