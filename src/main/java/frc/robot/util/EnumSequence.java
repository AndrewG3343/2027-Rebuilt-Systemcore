package frc.robot.util;

public interface EnumSequence<T extends Enum<T>> {

    @SuppressWarnings("unchecked")
    private T getDelta(T value, int delta) {
        Enum<T>[] values = value.getClass().getEnumConstants();
        T[] filteredFields = getFilteredOutFields();
        if (values.length == 0 || (filteredFields != null && values.length <= filteredFields.length)) return null;
        try {
            T plusDelta = (T) values[MiscUtils.modWrapNegative(value.ordinal() + delta, values.length)];
            while (filteredFields != null && MiscUtils.arrayContains(filteredFields, plusDelta)) {
                plusDelta = (T) values[MiscUtils.modWrapNegative(plusDelta.ordinal() + Integer.signum(delta), values.length)];
            }
            return plusDelta;
        } catch (ClassCastException e) {
            return null;
        }
    }

    default T[] getFilteredOutFields() {
        return null;
    }

    @SuppressWarnings("unchecked")
    default T getDeltaNextEnumSequenceValue(int delta) {
        try {
            return getDelta((T) this, delta);
        } catch (ClassCastException e) {
            return null;
        }
    }
}
