package com.marswars.util;

import java.util.concurrent.atomic.AtomicInteger;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;

/**
 * Creates {@link Alert}s the way WPILib 2026 did: from just a message and a level.
 *
 * <p>A WPILib 2027 alert also needs an ID that is unique among alerts of the same level, and
 * creating a second alert with a used ID throws. MW-Lib classes that own alerts are constructed
 * more than once (one per swerve module, one per auto, again in every unit test), so each alert
 * made here gets its own generated ID.
 */
public final class Alerts {
    private static final AtomicInteger next_id_ = new AtomicInteger();

    private Alerts() {}

    /** Creates an inactive alert with this text, shown in the default "Alerts" group. */
    public static Alert create(String text, Level level) {
        return new Alert("mwlib-" + next_id_.getAndIncrement(), text, level);
    }
}
