package frc.robot.util;

import java.util.Optional;

import org.wpilib.epilogue.Logged;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import frc.robot.subsystems.Floor;

@Logged
public class ShiftUtil extends SudoSubsystem {
    private Optional<Boolean> allianceWon = Optional.empty();
    private Shifts currentShift = Shifts.SHIFT_TRANSITION;
    private int currentShiftIndex = 0;
    private double currentTime = 0;
    private static final boolean WON_AUTO_DEFAULT = true;

    public static enum Shifts {
        SHIFT_TRANSITION(130, ShiftActivation.ALWAYS),
        SHIFT_1(105, ShiftActivation.LOSER),
        SHIFT_2(80, ShiftActivation.WINNER),
        SHIFT_3(55, ShiftActivation.LOSER),
        SHIFT_4(30, ShiftActivation.WINNER),
        SHIFT_ENDGAME(0, ShiftActivation.ALWAYS),
        SHIFT_AUTON(0, ShiftActivation.ALWAYS);

        private static enum ShiftActivation {
            ALWAYS,
            WINNER,
            LOSER
        }

        public static final Shifts[] TELE_ORDER = new Shifts[] {
                SHIFT_AUTON,
                SHIFT_TRANSITION,
                SHIFT_1,
                SHIFT_2,
                SHIFT_3,
                SHIFT_4,
                SHIFT_ENDGAME
        };

        public final double matchTimeSecs;
        private final ShiftActivation activation;

        Shifts(double matchTimeSecs, ShiftActivation activation) {
            this.matchTimeSecs = matchTimeSecs;
            this.activation = activation;
        }

        public boolean shiftIsActive(boolean wonAuto) {
            return switch (activation) {
                case ALWAYS -> true;
                case WINNER -> wonAuto;
                case LOSER -> !wonAuto;
            };
        }
    }

    public boolean wonAuto() {
        return allianceWon.orElse(WON_AUTO_DEFAULT);
    }

    public String wonAutoDisplay() {
        return wonAuto() ? "WON" : "LOST";
    }

    public String getCurrentTimeMinSec() {
        if (currentTime < 0)
            return "Waiting for time...";
        return ((int) Floor.math(currentTime / 60)) + ":" + MiscUtils.roundToPlaceFixedUnit(currentTime % 60, 2, 2);
    }

    public void update() {
        if (RobotState.isAutonomous()) {
            currentShift = Shifts.SHIFT_AUTON;
            currentShiftIndex = 0;
        } else {
            for (var i = 1; i < Shifts.TELE_ORDER.length; i++)
                if (currentTime > Shifts.TELE_ORDER[i].matchTimeSecs && Shifts.TELE_ORDER[i] != Shifts.SHIFT_AUTON) {
                    currentShift = Shifts.TELE_ORDER[i];
                    currentShiftIndex = MiscUtils.indexOf(Shifts.TELE_ORDER, currentShift);
                    break;
                }
        }

        if (allianceWon.isEmpty()) {
            var alliance = MatchState.getAlliance();
            var gameSpecific = MatchState.getGameData();
            if (alliance.isPresent() && gameSpecific.isPresent() && !gameSpecific.get().isBlank()
                    && !RobotState.isAutonomous()) {
                allianceWon = Optional.of(MatchState.getAlliance()
                        .get() == switch (MatchState.getGameData().get().toLowerCase()
                                .charAt(0)) {
                            case 'r' -> Alliance.RED;
                            default -> Alliance.BLUE;
                        });
            }
        }
        currentTime = MatchState.getMatchTime();
    }

    public Shifts getCurrentShift() {
        return currentShift;
    }

    public double timeLeftInShift() {
        return Math.max(0,
                (RobotState.isAutonomous() || currentShift == Shifts.SHIFT_ENDGAME
                        || !(currentShift.shiftIsActive(wonAuto())
                                && Shifts.TELE_ORDER[currentShiftIndex + 1].shiftIsActive(wonAuto())))
                                        ? currentTime - currentShift.matchTimeSecs
                                        : currentTime - Shifts.TELE_ORDER[currentShiftIndex + 1].matchTimeSecs);
    }

    public boolean currentShiftActive() {
        return RobotState.isAutonomous() || currentShift.shiftIsActive(wonAuto());
    }

    public boolean nextShiftActive() {
        return RobotState.isAutonomous()
                || Shifts.TELE_ORDER[Math.min(currentShiftIndex + 1, Shifts.TELE_ORDER.length - 1)]
                        .shiftIsActive(wonAuto());
    }

    @Override
    public void periodic() {
        update();
    }

    @Override
    public void robotPeriodic() {
    }
}
