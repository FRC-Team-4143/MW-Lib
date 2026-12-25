package com.marswars.logging;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.Arrays;
import java.util.Random;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.tukaani.xz.LZMA2Options;
import org.tukaani.xz.XZOutputStream;
import org.wpilib.datalog.DataLogWriter;
import org.wpilib.datalog.StringLogEntry;
import org.wpilib.hardware.hal.HAL;

/** Replay picks the robot's constants from this metadata, so every kind of log must give it up. */
class MwLogMetadataTest {
    @TempDir Path folder_;

    @BeforeAll
    static void setUp() {
        assertTrue(HAL.initialize());
    }

    /** A log with the robot name first and then noise that doesn't compress, like a real match. */
    private static byte[] log() {
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        try (DataLogWriter writer = new DataLogWriter(bytes)) {
            new StringLogEntry(writer, "/RealMetadata/RobotName").append("BetaBot", 1);
            StringLogEntry noise = new StringLogEntry(writer, "/Noise");
            Random random = new Random(4143);
            for (int i = 0; i < 20_000; i++) {
                noise.append(Long.toHexString(random.nextLong()), i + 2);
                if (i % 100 == 0) {
                    writer.flush(); // WPILib 2027.1 beta 1 garbles streams that are rarely flushed
                }
            }
            writer.flush();
        }
        return bytes.toByteArray();
    }

    private static byte[] compress(byte[] log) throws IOException {
        ByteArrayOutputStream bytes = new ByteArrayOutputStream();
        try (XZOutputStream xz = new XZOutputStream(bytes, new LZMA2Options(0))) {
            xz.write(log);
        }
        return bytes.toByteArray();
    }

    private String robotNameIn(String file_name, byte[] contents) throws IOException {
        Path file = Files.write(folder_.resolve(file_name), contents);
        return MwLog.readMetadata(file.toString(), "RobotName");
    }

    @Test
    void readsUncompressedLogs() throws IOException {
        assertEquals("BetaBot", robotNameIn("a.wpilog", log()));
    }

    @Test
    void readsCompressedLogs() throws IOException {
        assertEquals("BetaBot", robotNameIn("a.wpilogxz", compress(log())));
    }

    @Test
    void readsACompressedLogCutShortByPoweringOff() throws IOException {
        byte[] whole = compress(log());
        assertEquals(
                "BetaBot", robotNameIn("a.wpilogxz", Arrays.copyOf(whole, whole.length * 2 / 3)));
    }

    @Test
    void missingKeyIsNull() throws IOException {
        Path file = Files.write(folder_.resolve("a.wpilog"), log());
        assertNull(MwLog.readMetadata(file.toString(), "NotThere"));
    }
}
