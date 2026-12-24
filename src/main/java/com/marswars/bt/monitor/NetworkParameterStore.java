package com.marswars.bt.monitor;

import com.marswars.bt.core.ParameterStore;
import com.marswars.bt.core.PortInfo;
import com.marswars.bt.core.PortType;
import java.util.HashMap;
import java.util.Map;
import org.wpilib.tunable.Tunable;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/**
 * Tree parameters as dashboard-editable NetworkTables entries under {@code /Tuning/<key>} (the same
 * place as {@code MwLog.tunable}). Numbers ({@code int}, {@code double}) become number entries,
 * {@code bool} a boolean entry, anything else a string entry. They are WPILib tunables,
 * which AdvantageKit records, so edits are logged and replay identically. Values do not persist across reboots: copy settled
 * values back into the XML default.
 *
 * <p>When a reloaded XML changes a parameter's default, the entry follows the new default unless
 * someone has tuned it (its value differs from the old default).
 */
public final class NetworkParameterStore implements ParameterStore {
    public static final String PREFIX = "/Tuning/";

    private record Entry(Object input, String defaultValue) {}

    private final Map<String, Entry> entries_ = new HashMap<>();

    @Override
    public synchronized Object value(String key, PortInfo port) {
        String def = port.defaultValue() == null ? "" : port.defaultValue();
        Entry entry = entries_.get(key);
        if (entry == null) {
            entry = new Entry(create(PREFIX + key, port, def), def);
            entries_.put(key, entry);
        } else if (!entry.defaultValue().equals(def)) {
            // XML default edited and reloaded: follow it unless the value was tuned.
            followDefault(entry.input(), port, entry.defaultValue(), def);
            entry = new Entry(entry.input(), def);
            entries_.put(key, entry);
        }
        return read(entry.input(), port);
    }

    private static Object create(String path, PortInfo port, String def) {
        return switch (port.type()) {
            case INT, DOUBLE -> Tunables.addDouble(path, number(port, def));
            case BOOLEAN -> Tunables.addBoolean(path, bool(port, def));
            default -> Tunables.addValue(path, def);
        };
    }

    /** Moves an entry still at its old default to the new one; a tuned entry is left alone. */
    private static void followDefault(Object input, PortInfo port, String oldDef, String def) {
        switch (input) {
            case TunableDouble n when n.get() == number(port, oldDef) -> n.set(number(port, def));
            case TunableBoolean b when b.get() == bool(port, oldDef) -> b.set(bool(port, def));
            case Tunable<?> s when oldDef.equals(s.get()) -> asString(s).set(def);
            default -> {}
        }
    }

    private static Object read(Object input, PortInfo port) {
        return switch (input) {
            case TunableDouble n when port.type() == PortType.INT -> (int) Math.round(n.get());
            case TunableDouble n -> n.get();
            case TunableBoolean b -> b.get();
            default -> asString(input).get();
        };
    }

    @SuppressWarnings("unchecked") // create() only makes Tunable<String> for the other port types
    private static Tunable<String> asString(Object input) {
        return (Tunable<String>) input;
    }

    private static boolean bool(PortInfo port, String def) {
        return Boolean.TRUE.equals(ParameterStore.typed(port, def));
    }

    private static double number(PortInfo port, String def) {
        Object v = ParameterStore.typed(port, def.isEmpty() ? "0" : def);
        return ((Number) v).doubleValue();
    }
}
