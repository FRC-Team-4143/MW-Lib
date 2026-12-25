package com.marswars.logging;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.List;
import java.util.TreeSet;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;

/**
 * Unit tests only: collects every key the code really logs, and names the messy ones.
 *
 * <pre>{@code
 * LogKeyAudit.start(); // before building anything
 * RobotContainer.getInstance().doControlLoop();
 * assertEquals(List.of(), LogKeyAudit.problems());
 * }</pre>
 *
 * <p>Only code that runs is checked, so put the subsystems through their states first.
 */
public final class LogKeyAudit {
    private static LogTable entry_;

    /** Records log keys in memory, without starting AdvantageKit or writing files. */
    public static void start() {
        MwLog.skipInit();
        try {
            // AdvantageKit has no way to log in a unit test, so reach into its Logger
            entry_ = (LogTable) field("entry").get(null);
            field("outputTable").set(null, entry_.getSubtable("RealOutputs"));
            field("running").set(null, true);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("AdvantageKit's Logger changed; update LogKeyAudit", e);
        }
    }

    /** Stops recording, so later tests in the same process aren't affected. */
    public static void stop() {
        try {
            field("running").set(null, false);
        } catch (ReflectiveOperationException e) {
            throw new IllegalStateException("AdvantageKit's Logger changed; update LogKeyAudit", e);
        }
    }

    /**
     * @return every log and tunable key so far, such as {@code RealOutputs/Robot/State}
     */
    public static List<String> keys() {
        TreeSet<String> keys = new TreeSet<>();
        for (String key : entry_.getAll(false).keySet()) {
            keys.add(key.startsWith("/") ? key.substring(1) : key);
        }
        for (String key : MwLog.tunableKeys()) {
            keys.add("Tuning/" + key);
        }
        // Struct layouts, written by AdvantageKit
        keys.removeIf(key -> key.startsWith(".schema"));
        // WPILib picks the names inside a dashboard widget, such as a Mechanism2d; keep its folder
        for (String type_key : keys.stream().filter(key -> key.endsWith("/.type")).toList()) {
            String widget = type_key.substring(0, type_key.length() - ".type".length());
            keys.removeIf(key -> key.startsWith(widget));
            keys.add(widget.substring(0, widget.length() - 1));
        }
        return new ArrayList<>(keys);
    }

    /**
     * @return a line for every key that breaks a rule; empty if the tree is clean
     */
    public static List<String> problems() {
        List<String> problems = new ArrayList<>();
        for (String key : keys()) {
            String problem = problem(key);
            if (problem != null) {
                problems.add(key + ": " + problem);
            }
        }
        return problems;
    }

    /**
     * Checks one key: PascalCase names (gains such as {@code kP} are fine), no spaces, no empty
     * folder, and no folder repeated inside itself.
     *
     * @param key a log key with {@code /} between folders
     * @return what is wrong with it, or null
     */
    static String problem(String key) {
        String previous = "";
        for (String name : key.split("/", -1)) {
            if (name.isEmpty()) {
                return "empty folder name (a double, leading or trailing /)";
            }
            if (name.chars().anyMatch(Character::isWhitespace)) {
                return "\"" + name + "\" has a space";
            }
            if (Character.isLowerCase(name.charAt(0)) && !name.matches("k[A-Z]+")) {
                return "\"" + name + "\" should start with a capital";
            }
            if (name.equals(previous)) {
                return "\"" + name + "\" is inside itself";
            }
            previous = name;
        }
        return null;
    }

    private static Field field(String name) throws NoSuchFieldException {
        Field field = Logger.class.getDeclaredField(name);
        field.setAccessible(true);
        return field;
    }

    private LogKeyAudit() {}
}
