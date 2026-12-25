package com.marswars.logging;

import com.marswars.util.Alerts;
import org.wpilib.system.Timer;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
import com.marswars.util.RobotIdentity;
import org.wpilib.units.Unit;
import org.wpilib.datalog.DataLogReader;
import org.wpilib.datalog.DataLogRecord;
import org.wpilib.util.struct.StructSerializable;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.power.PowerDistribution;
import com.ctre.phoenix6.SignalLogger;
import java.io.EOFException;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.nio.ByteBuffer;
import java.util.NoSuchElementException;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.DoubleConsumer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.tukaani.xz.XZInputStream;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

/**
 * Logging facade for MW-Lib. Wraps AdvantageKit's Logger with DogLog-compatible call signatures
 * so all log/tunable call sites in both repos are a mechanical DogLog→MwLog find/replace.
 *
 * <p>Call MwLog.init(BuildConstants.class) once (SubsystemManager does this). All other methods
 * are safe to call before init returns (Logger queues them). Call MwLog.periodic() at the top of
 * each control loop to poll tunables and fire onChange consumers.
 */
public final class MwLog {

    private MwLog() {}

    private static boolean initialized_ = false;

    /** Where vendor logs wait to be copied into the robot log; the path AdvantageKit recommends. */
    private static final String VENDOR_LOG_DIRECTORY = "/home/systemcore/logs/";

    /** Metadata is in the first loop's data, so only this much of a log is read to find it. */
    private static final int METADATA_SEARCH_BYTES = 8 * 1024 * 1024;

    /** The robot's log file writer; null in simulation and replay. */
    private static WPILOGWriter robot_log_writer_ = null;

    // Tunable registry — AdvantageKit logs and replays the values (its tunable backend);
    // we only need to detect value changes and invoke the consumer.
    private record TunableEntry(
            String key, TunableDouble number, double[] last, DoubleConsumer consumer) {}
    private static final List<TunableEntry> tunables_ = new ArrayList<>();

    // time()/timeEnd() registry
    private static final Map<String, Double> timing_starts_ = new HashMap<>();

    // Live NT metadata publishers (visible on dashboards, distinct from Logger.recordMetadata
    // which bakes the same info into the log file for replay/AdvantageScope's metadata pane)
    private static final StringPublisher project_name_pub_ =
            NetworkTableInstance.getDefault().getStringTopic("/Metadata/PROJECT_NAME").publish();
    private static final StringPublisher git_sha_pub_ =
            NetworkTableInstance.getDefault().getStringTopic("/Metadata/GIT_SHA").publish();
    private static final StringPublisher git_date_pub_ =
            NetworkTableInstance.getDefault().getStringTopic("/Metadata/GIT_DATE").publish();
    private static final StringPublisher git_branch_pub_ =
            NetworkTableInstance.getDefault().getStringTopic("/Metadata/GIT_BRANCH").publish();
    private static final StringPublisher build_date_pub_ =
            NetworkTableInstance.getDefault().getStringTopic("/Metadata/BUILD_DATE").publish();
    private static final StringPublisher dirty_pub_ =
            NetworkTableInstance.getDefault().getStringTopic("/Metadata/DIRTY").publish();
    private static final StringPublisher mwlib_version_pub_ =
            NetworkTableInstance.getDefault().getStringTopic("/Metadata/MWLIB_VERSION").publish();

    private static final Alert dirty_alert_ =
            Alerts.create("Dirty git directory, this can lead to unreproducible results", Level.LOW);

    // -------------------------------------------------------------------------
    // Lifecycle
    // -------------------------------------------------------------------------

    /** For {@link LogKeyAudit}: makes {@link #init} do nothing, so a test writes no log files. */
    static synchronized void skipInit() {
        initialized_ = true;
    }

    /** The key of every tunable registered so far. */
    static List<String> tunableKeys() {
        return tunables_.stream().map(TunableEntry::key).toList();
    }

    /** Idempotent. Sets up data receivers and calls Logger.start(). */
    public static synchronized void init(Object buildConstants) {
        if (initialized_) return;
        initialized_ = true;

        recordMetadata(buildConstants);
        recordMwLibVersion();
        Logger.recordMetadata("RobotName", RobotIdentity.getInstance().getRobotName());

        // Tunables publish at the path they are given (/Tuning/..., /SmartDashboard/...), not under
        // WPILib 2027's default /Tunables, so dashboard layouts keep their topics.
        Logger.setTunablePrefix("");

        // Logs are compressed (.wpilogxz). Replay output isn't: replay runs as fast as it can,
        // and compressing would slow it down.
        if (RobotBase.isSimulation()) {
            String replayPath = replayLogPath();
            if (replayPath != null) {
                Logger.setReplaySource(new WPILOGReader(replayPath));
                Logger.addDataReceiver(
                        new WPILOGWriter(LogFileUtil.addPathSuffix(replayPath, "_replay"))
                                .withNoCompression());
            } else {
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
            }
        } else {
            robot_log_writer_ = new WPILOGWriter(); // the USB drive, /U/logs
            Logger.addDataReceiver(robot_log_writer_);
            Logger.addDataReceiver(new NT4Publisher());
            // Copies Phoenix's own .hoot logs (every CAN signal, full rate) into the robot log
            Logger.setVendorLogDirectory(VENDOR_LOG_DIRECTORY);
        }

        Logger.start();

        // After Logger.start, which creates the folder. Phoenix starts logging by itself.
        if (RobotBase.isReal()) {
            SignalLogger.setPath(VENDOR_LOG_DIRECTORY);
        }
    }

    /**
     * Logs the power distribution board's channel currents, voltage and faults. AdvantageKit 2027
     * no longer finds the board by itself, so call this once, before {@link #init}.
     *
     * @param board the robot's REV PDH or CTRE PDP
     */
    public static void enablePowerDistributionLogging(PowerDistribution board) {
        Logger.enablePowerDistributionLogging(board);
    }

    /**
     * True while log data is being lost: no USB drive, a failed file, or a logger that can't keep
     * up. AdvantageKit already shows a Driver Station alert; use this to drive an LED in the pit.
     *
     * @return true if this run's log is missing or incomplete
     */
    public static boolean hasLoggingFault() {
        return Logger.getReceiverQueueFault()
                || (robot_log_writer_ != null && robot_log_writer_.getFailedFault());
    }

    /** True when running a log replay (AKIT_LOG_PATH env var is set). */
    public static boolean isReplay() {
        return Logger.hasReplaySource();
    }

    /**
     * Path of the log being replayed (the AKIT_LOG_PATH env var), or null when not replaying.
     * Safe to call before init.
     */
    public static String replayLogPath() {
        return System.getenv("AKIT_LOG_PATH");
    }

    /**
     * Reads a metadata value (recorded via Logger.recordMetadata on the original robot) out of the
     * log being replayed. Returns null when not replaying, or when the log has no such key. Safe
     * to call before init — reads the file directly rather than going through the Logger.
     *
     * @param key the metadata key, e.g. "RobotName"
     * @return the recorded value, or null
     */
    public static String readReplayMetadata(String key) {
        String path = replayLogPath();
        return path == null ? null : readMetadata(path, key);
    }

    /** Reads one metadata value from a .wpilog or .wpilogxz file, or null if it isn't there. */
    static String readMetadata(String path, String key) {
        String entry_name = "/RealMetadata/" + key;
        try {
            DataLogReader reader = new DataLogReader(readLogStart(path));
            if (!reader.isValid()) {
                return null;
            }
            int target_entry = -1;
            for (DataLogRecord record : reader) {
                if (record.isStart()) {
                    DataLogRecord.StartRecordData start = record.getStartData();
                    if (entry_name.equals(start.name)) {
                        target_entry = start.entry;
                    }
                } else if (!record.isControl() && record.getEntry() == target_entry) {
                    // Metadata is written once at log start
                    return record.getString();
                }
            }
        } catch (NoSuchElementException e) {
            return null; // the part that was read ends inside a record
        } catch (IOException e) {
            System.err.println("MwLog: failed to read replay metadata: " + e.getMessage());
        }
        return null;
    }

    /** The first part of a log file, decompressed. */
    private static ByteBuffer readLogStart(String path) throws IOException {
        try (InputStream file = new FileInputStream(path);
                InputStream log = path.endsWith(".wpilogxz") ? new XZInputStream(file) : file) {
            byte[] start = new byte[METADATA_SEARCH_BYTES];
            int length = 0;
            try {
                // Small reads: one that reaches the cut below loses everything it had read
                int read = log.read(start, 0, 4096);
                while (read > 0) {
                    length += read;
                    read = log.read(start, length, Math.min(4096, start.length - length));
                }
            } catch (EOFException e) {
                // Normal: switching the robot off cuts a compressed log short
            }
            return ByteBuffer.wrap(start, 0, length).slice();
        }
    }

    /** Deterministic loop timestamp in seconds (sourced from the log during replay). */
    public static double timestampSeconds() {
        return Logger.getTimestampNanos() / 1e9;
    }

    /**
     * Call once at the top of each control loop. Polls tunables and fires onChange consumers when
     * a value has changed since last loop.
     */
    public static void periodic() {
        for (TunableEntry entry : tunables_) {
            double current = entry.number().get();
            if (current != entry.last()[0]) {
                entry.last()[0] = current;
                entry.consumer().accept(current);
            }
        }
    }

    // -------------------------------------------------------------------------
    // Tunables
    // -------------------------------------------------------------------------

    /**
     * Registers a live-tunable double backed by a NetworkTables entry under /Tuning/.
     * The consumer is fired immediately with defaultValue, then on every subsequent change.
     * Tunable changes are captured in the log and replay identically.
     */
    public static void tunable(String key, double defaultValue, DoubleConsumer onChange) {
        TunableDouble number = Tunables.addDouble("/Tuning/" + key, defaultValue);
        // Use a single-element array so the lambda can capture a mutable reference
        double[] last = {defaultValue};
        tunables_.add(new TunableEntry(key, number, last, onChange));
        onChange.accept(defaultValue);
    }

    // -------------------------------------------------------------------------
    // Timing
    // -------------------------------------------------------------------------

    /**
     * Starts a named timer. {@link #timeEnd} logs the time since.
     *
     * @param key the log key, ending in {@code Ms}
     */
    public static void time(String key) {
        timing_starts_.put(key, Timer.getMonotonicTimestamp());
    }

    /**
     * Logs the milliseconds since {@link #time} was called with the same key. Uses the real clock:
     * AdvantageKit freezes the loop clock, which would always measure 0.
     */
    public static void timeEnd(String key) {
        double elapsed_ms = takeElapsedMillis(key);
        if (!Double.isNaN(elapsed_ms)) {
            Logger.recordOutput(key, elapsed_ms);
        }
    }

    /** Stops the timer. Returns NaN if it wasn't started. */
    static double takeElapsedMillis(String key) {
        Double start = timing_starts_.remove(key);
        return start == null ? Double.NaN : (Timer.getMonotonicTimestamp() - start) * 1000.0;
    }

    // -------------------------------------------------------------------------
    // log overloads (mirrors the DogLog.log signatures in use across both repos)
    // -------------------------------------------------------------------------

    public static void log(String key, double value)                    { Logger.recordOutput(key, value); }
    public static void log(String key, double value, Unit unit)         { Logger.recordOutput(key, value, unit); }
    public static void log(String key, double[] value)                  { Logger.recordOutput(key, value); }
    /** The unit is not recorded: AdvantageKit has no unit overload for arrays. */
    public static void log(String key, double[] value, Unit unit)       { Logger.recordOutput(key, value); }
    public static void log(String key, boolean value)                   { Logger.recordOutput(key, value); }
    public static void log(String key, long value)                      { Logger.recordOutput(key, value); }
    public static void log(String key, String value)                    { Logger.recordOutput(key, value); }
    public static void log(String key, String[] value)                  { Logger.recordOutput(key, value); }
    public static <E extends Enum<E>> void log(String key, E value)     { Logger.recordOutput(key, value); }

    /** Logs a 2D mechanism drawing. Call every loop: the drawing is re-read each time. */
    public static void log(String key, LoggedMechanism2d value)         { Logger.recordOutput(key, value); }

    /** Logs any single WPI struct (Pose2d, Pose3d, ChassisVelocities, Rotation2d, …). */
    public static <T extends StructSerializable> void log(String key, T value) {
        Logger.recordOutput(key, value);
    }

    /** Logs any WPI struct array (SwerveModuleVelocity[], SwerveModulePosition[], Pose2d[], …). */
    public static <T extends StructSerializable> void log(String key, T[] value) {
        Logger.recordOutput(key, value);
    }

    // -------------------------------------------------------------------------
    // Private helpers
    // -------------------------------------------------------------------------

    /**
     * Records the version of MW-Lib itself, read from the consuming jar's manifest
     * (set at publish time — see publish.gradle). Null when MW-Lib isn't running from a
     * published jar (e.g. local dev builds), in which case "dev" is recorded instead.
     */
    private static void recordMwLibVersion() {
        String version = MwLog.class.getPackage().getImplementationVersion();
        if (version == null) {
            version = "dev";
        }
        Logger.recordMetadata("MwLibVersion", version);
        mwlib_version_pub_.set(version);
    }

    private static void recordMetadata(Object buildConstants) {
        try {
            Class<?> clazz =
                    (buildConstants instanceof Class<?>)
                            ? (Class<?>) buildConstants
                            : buildConstants.getClass();

            String projectName = (String) clazz.getField("MAVEN_NAME").get(null);
            String gitSha      = (String) clazz.getField("GIT_SHA").get(null);
            String gitDate     = (String) clazz.getField("GIT_DATE").get(null);
            String gitBranch   = (String) clazz.getField("GIT_BRANCH").get(null);
            String buildDate   = (String) clazz.getField("BUILD_DATE").get(null);
            int dirtyFlag      = (int) clazz.getField("DIRTY").get(null);

            // Bake metadata into the log file itself (replay/AdvantageScope's metadata pane)
            Logger.recordMetadata("ProjectName", projectName);
            Logger.recordMetadata("GitSHA",      gitSha);
            Logger.recordMetadata("GitDate",     gitDate);
            Logger.recordMetadata("GitBranch",   gitBranch);
            Logger.recordMetadata("BuildDate",   buildDate);
            Logger.recordMetadata("Dirty",       String.valueOf(dirtyFlag));

            // Publish the same info live to NetworkTables (visible on dashboards while running)
            project_name_pub_.set(projectName);
            git_sha_pub_.set(gitSha.length() > 7 ? gitSha.substring(0, 7) : gitSha);
            git_date_pub_.set(gitDate);
            git_branch_pub_.set(gitBranch);
            build_date_pub_.set(buildDate);
            switch (dirtyFlag) {
                case 0:
                    dirty_pub_.set("All changes committed");
                    dirty_alert_.set(false);
                    break;
                case 1:
                    dirty_pub_.set("Uncommitted changes");
                    dirty_alert_.set(true);
                    break;
                default:
                    dirty_pub_.set("Unknown");
                    break;
            }
        } catch (Exception e) {
            System.err.println("MwLog: failed to record metadata: " + e.getMessage());
        }
    }
}
