package frc.robot;

import static org.wpilib.units.Units.RPM;
import static org.wpilib.units.Units.Rotations;

import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

import org.wpilib.epilogue.Logged;
import org.wpilib.math.interpolation.InterpolatingMatrixTreeMap;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.linalg.Vector;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N4;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.ShooterConstants;
import frc.robot.subsystems.Shooter;
import frc.robot.subsystems.ShooterHood;
import frc.robot.util.EnumSequence;
import frc.robot.util.PIDStruct;

@Logged
public class ShooterSquared {

    public static final InterpolatingMatrixTreeMap<Double, N4, N1> shooterTableMVR = new InterpolatingMatrixTreeMap<>();
    public static final InterpolatingMatrixTreeMap<Double, N4, N1> shooterTableBps = new InterpolatingMatrixTreeMap<>();
    public static final InterpolatingMatrixTreeMap<Double, N4, N1> shooterTableIndoor = new InterpolatingMatrixTreeMap<>();
    public static final InterpolatingMatrixTreeMap<Double, N4, N1> shooterTableBPS = new InterpolatingMatrixTreeMap<>();
    public static final InterpolatingMatrixTreeMap<Double, N4, N1> shuttleTable = new InterpolatingMatrixTreeMap<>();

    private final Shooter leftShooter = new Shooter(true);

    private final Shooter rightShooter = new Shooter(false);

    // private Trigger hopperEmpty = new Trigger(() -> !(leftShooter.getBallFlag()
    // || rightShooter.getBallFlag()))
    // .debounce(ShooterConstants.HOPPER_EMPTY_SHOOTING_GAP_THRESHOLD);

    private double shooterSpeedOffset = 0;
    private static final AngularVelocity SPEED_NUDGE = RPM.of(50);

    private final ShooterHood hood = new ShooterHood();

    private ShooterTable currentTable = ShooterTable.ST_INDOOR;
    private ShuttleMode shuttleMode = ShuttleMode.LEFT;

    public enum ShuttleMode implements EnumSequence<ShuttleMode> {
        LEFT,
        RIGHT,
        FAR;

        public boolean isLeft() {
            return switch(this) {
                case LEFT -> true;
                case RIGHT -> false;
                case FAR -> true;
            };
        }
    }

    public enum ShooterTable implements EnumSequence<ShooterTable> {
        ST_BPS,
        ST_ROPE,
        ST_INDOOR,
        ST_SHUTTLE;

        @Override
        public ShooterTable[] getFilteredOutFields() {
            return new ShooterTable[] { ST_SHUTTLE };
        }

        public PIDStruct getKickerConfig(boolean right) {
            return switch (this) {
                case ST_BPS -> right ? Constants.ShooterConstants.VoltagePID.rightPidConstantsKVroom
                        : Constants.ShooterConstants.VoltagePID.leftPidConstantsKVroom;
                default -> right ? Constants.ShooterConstants.VoltagePID.rightPidConstantsK
                        : Constants.ShooterConstants.VoltagePID.leftPidConstantsK;
            };
        }

        public InterpolatingMatrixTreeMap<Double, N4, N1> getShooterTable() {
            return switch (this) {
                case ST_BPS -> shooterTableBps;
                case ST_ROPE -> shooterTableMVR;
                case ST_SHUTTLE -> shuttleTable;
                case ST_INDOOR -> shooterTableIndoor;
            };
        }

        public double getKicker() {
            return switch (this) {
                case ST_BPS -> 2910;
                case ST_ROPE -> 2600;
                case ST_SHUTTLE -> 2910;
                case ST_INDOOR -> 2910;
            };
        }

        public double getRamp() {
            return switch (this) {
                case ST_BPS -> 0.825;
                case ST_INDOOR -> 0.825;
                case ST_ROPE -> 0.775;
                case ST_SHUTTLE -> 0.825;
            };
        }
    }

    public enum ShooterStage {
        FINAL,
        KICKER,
        RAMP,
        PIVOT
    }

    /* Distance PivotAngle, VelocityF, VelocityK, VbusR */
    public ShooterSquared() {

        shooterTableMVR.put(0.0,
                VecBuilder.fill(1.25, 2550, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableMVR.put(4.5,
                VecBuilder.fill(1.25, 2550, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableMVR.put(5.5,
                VecBuilder.fill(2.25, 2450, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableMVR.put(9.0,
                VecBuilder.fill(2.75, 2950, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableMVR.put(13.0,
                VecBuilder.fill(3.75, 3350, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableMVR.put(16.5,
                VecBuilder.fill(5.25, 3600, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));

        shooterTableBps.put(0.0,
                VecBuilder.fill(1.25, 2550, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableBps.put(4.5,
                VecBuilder.fill(1.25, 2550, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableBps.put(5.5,
                VecBuilder.fill(2.25, 2450, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableBps.put(9.0, // 2925 -> 3k
                VecBuilder.fill(2.75, 3000, ShooterTable.ST_BPS.getKicker(), ShooterTable.ST_BPS.getRamp()));
        shooterTableBps.put(13.0, // 3300 -> 3350 (pre q14), -> 3450 (pre q60)
                VecBuilder.fill(3.75, 3450, ShooterTable.ST_BPS.getKicker(), ShooterTable.ST_BPS.getRamp()));
        shooterTableBps.put(16.5, // 3550 -> 3650 (pre q14)
                VecBuilder.fill(5.25, 3650, ShooterTable.ST_BPS.getKicker(), ShooterTable.ST_BPS.getRamp()));

        shooterTableIndoor.put(0.0,
                VecBuilder.fill(1.25, 2550, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableIndoor.put(4.5,
                VecBuilder.fill(1.25, 2550, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableIndoor.put(5.5,
                VecBuilder.fill(2.25, 2450, ShooterTable.ST_ROPE.getKicker(), ShooterTable.ST_ROPE.getRamp()));
        shooterTableIndoor.put(9.0,
                VecBuilder.fill(3.25, 2900, ShooterTable.ST_INDOOR.getKicker(), ShooterTable.ST_INDOOR.getRamp()));
        shooterTableIndoor.put(13.0,
                VecBuilder.fill(4.5, 3200, ShooterTable.ST_INDOOR.getKicker(), ShooterTable.ST_INDOOR.getRamp()));
        shooterTableIndoor.put(16.5,
                VecBuilder.fill(6.25, 3600, ShooterTable.ST_INDOOR.getKicker(), ShooterTable.ST_INDOOR.getRamp()));

        shuttleTable.put(0.0,
                VecBuilder.fill(4.5, 2750, ShooterTable.ST_SHUTTLE.getKicker(), ShooterTable.ST_SHUTTLE.getRamp()));
        shuttleTable.put(12.0,
                VecBuilder.fill(4.5, 2750, ShooterTable.ST_SHUTTLE.getKicker(), ShooterTable.ST_SHUTTLE.getRamp()));
        shuttleTable.put(20.0,
                VecBuilder.fill(5.75, 3550, ShooterTable.ST_SHUTTLE.getKicker(), ShooterTable.ST_SHUTTLE.getRamp()));
        shuttleTable.put(27.0,
                VecBuilder.fill(7.0, 5150, ShooterTable.ST_SHUTTLE.getKicker() + 100, ShooterTable.ST_SHUTTLE.getRamp()));
        shuttleTable.put(80.0,
                VecBuilder.fill(7.7, 5150, 6000, ShooterTable.ST_SHUTTLE.getRamp()));

    }

    public ShuttleMode getShuttleMode() {
        return shuttleMode;
    }

    public void setShuttleMode(ShuttleMode shuttleMode) {
        this.shuttleMode = shuttleMode;
    }

    public ShooterTable getCurrentShooterTable() {
        return currentTable;
    }

    public void setShooterTable(ShooterTable table) {
        currentTable = table;
    }

    public double getShooterSpeedOffset() {
        return shooterSpeedOffset;
    }

    public void changeShooterSpeedOffset(double delta) {
        shooterSpeedOffset = shooterSpeedOffset + delta;
    }

    public void resetShooterSpeedOffset() {
        shooterSpeedOffset = 0;
    }

    public Command autoSysID(boolean shooterLeft, boolean isFinal) {
        return shooterLeft ? leftShooter.sysIDAuto(isFinal) : rightShooter.sysIDAuto(isFinal);
    }

    public Command sysIDTest(Boolean motorIsLeft, Direction dir, boolean isStatic, ShooterStage motor) {
        if (motorIsLeft) {
            if (motor == ShooterStage.FINAL) {
                return leftShooter.getSysIDCommandFinal(dir, isStatic);
            }
            if (motor == ShooterStage.KICKER) {
                return leftShooter.getSysIDCommandKicker(dir, isStatic);
            }
            return Commands.none();
        } else {
            if (motor == ShooterStage.FINAL) {
                return rightShooter.getSysIDCommandFinal(dir, isStatic);
            }
            if (motor == ShooterStage.KICKER) {
                return rightShooter.getSysIDCommandKicker(dir, isStatic);
            }
        }
        return Commands.none();
    }

    public Command sysIDTestAuton() {
        return leftShooter.sysIDAuto(true).alongWith(rightShooter.sysIDAuto(true)).andThen(Commands.waitSeconds(1),
                leftShooter.sysIDAuto(false).alongWith(rightShooter.sysIDAuto(false)));
    }

    public Command runPivotOpenLoopCommand(double vbus) {
        return Commands.runOnce(() -> hood.runPivotOpenLoopCommand(vbus));
    }

    public Command runPivotToPositionCommand(Angle position) {
        return Commands.runOnce(() -> hood.runPivotToPositionCommand(position));
    }

    public Command shootCommand(Angle angle, AngularVelocity velocityF, AngularVelocity velocityK, double vbusR) {
        return leftShooter
                .runShooterCommand(velocityF.plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                        velocityK, vbusR)
                .alongWith(hood.runPivotToPositionCommand(angle))
                .alongWith(rightShooter.runShooterCommand(velocityF.plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                        velocityK, vbusR));
    }

    public Command shootCommand(Angle angle, AngularVelocity velocityF, double vbusR) {
        return leftShooter
                .runShooterCommand(velocityF.plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                        velocityF.plus(SPEED_NUDGE.times(shooterSpeedOffset))
                                .times(Constants.ShooterConstants.KICKER_SHOOTER_RATIO),
                        vbusR)
                .alongWith(hood.runPivotToPositionCommand(angle))
                .alongWith(rightShooter.runShooterCommand(velocityF.plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                        velocityF.plus(SPEED_NUDGE.times(shooterSpeedOffset))
                                .times(Constants.ShooterConstants.KICKER_SHOOTER_RATIO),
                        vbusR));
    }

    public Command shootCommand(Angle angle, Current currentF, Current currentK, double vbusR) {
        return leftShooter.runShooterCommand(currentF, currentK, vbusR)
                .alongWith(runPivotToPositionCommand(angle))
                .alongWith(rightShooter.runShooterCommand(currentF, currentK, vbusR));
    }

    public Command shootCommand(double vbusF, double vbusK, double vbusR) {
        return leftShooter.runShooterCommand(vbusF, vbusK, vbusR)
                .alongWith(rightShooter.runShooterCommand(vbusF, vbusK, vbusR));
    }

    public Command shootCommandL(double vbusF, double vbusK, double vbusR) {
        return leftShooter.runShooterCommand(vbusF, vbusK, vbusR);
        // .alongWith(rightShooter.runShooterCommand(vbusF, vbusK, vbusR));
    }

    public Command shootCommandR(double vbusF, double vbusK, double vbusR) {
        return // leftShooter.runShooterCommand(vbusF, vbusK, vbusR)
        /* .alongWith( */rightShooter.runShooterCommand(vbusF, vbusK, vbusR);// );
    }

    public void resetTele() {
        leftShooter.off();
        rightShooter.off();
        hood.runDown();
    }

    public Command offCommand() {
        return leftShooter.offCommand().alongWith(rightShooter.offCommand()).alongWith(hood.runDownCommand());
    }

    public Command zeroHood() {
        return hood.zeroCommand();
    }

    // public void setKickerPID(Supplier<ShooterTable> table) {
    //     leftShooter.setKickerPID(table.get().getKickerConfig(false));
    //     rightShooter.setKickerPID(table.get().getKickerConfig(true));
    // }

    public Command shootCommand(DoubleSupplier distFromHubMetres, Supplier<ShooterTable> table) {
        return Commands.runOnce(() -> {
            var ste = new Vector<>(
                    table.get().getShooterTable().get(UnitConversions.metersToFeet(distFromHubMetres.getAsDouble())));
            var vf = ste.get(1);
            var vk = ste.get(2);
            var vr = ste.get(3);
            hood.runPivotToPosition(Rotations.of(ste.get(0)).times(Constants.ShooterConstants.HOOD_RATIO));
            leftShooter.runShooter(
                    RPM.of(vf).times(Constants.ShooterConstants.FINAL_SHOOTER_RATIO)
                            .plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                    RPM.of(vk).times(Constants.ShooterConstants.KICKER_SHOOTER_RATIO)
                            .plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                    vr);
            rightShooter.runShooter(
                    RPM.of(vf).times(Constants.ShooterConstants.FINAL_SHOOTER_RATIO)
                            .plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                    RPM.of(vk).times(Constants.ShooterConstants.KICKER_SHOOTER_RATIO)
                            .plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                    vr);
        }, leftShooter, rightShooter);
    }

    public Command shootCommand(DoubleSupplier distFromHubMetres, Supplier<ShooterTable> table, double vBusK) {
        return Commands.runOnce(() -> {
            var ste = new Vector<>(
                    table.get().getShooterTable().get(UnitConversions.metersToFeet(distFromHubMetres.getAsDouble())));
            var vf = ste.get(1);
            var vr = ste.get(3);
            hood.runPivotToPosition(Rotations.of(ste.get(0)).times(ShooterConstants.HOOD_RATIO));
            leftShooter.runShooter(
                    RPM.of(vf).times(ShooterConstants.FINAL_SHOOTER_RATIO).plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                    vBusK,
                    vr);
            rightShooter.runShooter(
                    RPM.of(vf).times(ShooterConstants.FINAL_SHOOTER_RATIO).plus(SPEED_NUDGE.times(shooterSpeedOffset)),
                    vBusK,
                    vr);
        }, leftShooter, rightShooter);
    }
public double getShooterTableAngle(double distFromHubMeters2, Supplier<ShooterTable> table){
     var ste = new Vector<>(
                    table.get().getShooterTable().get(UnitConversions.metersToFeet(distFromHubMeters2)));
    return ste.get(0);
}
    public Shooter getShooter(boolean left) {
        return left ? leftShooter : rightShooter;
    }

    public Vector<N4> getAngleVelocity(double distance) {
        return new Vector<>(shooterTableMVR.get(distance));
    }

    public Angle getShooterAngle() {
        return hood.getAngle();
    }
}
