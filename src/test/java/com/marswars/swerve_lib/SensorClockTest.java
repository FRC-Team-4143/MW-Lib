package com.marswars.swerve_lib;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.marswars.proxy_server.Packet;
import com.marswars.proxy_server.TimesyncRequest.TimesyncRequestData;
import com.marswars.proxy_server.TimesyncResponse;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/**
 * Background threads must stamp samples with the real clock, in seconds. AdvantageKit freezes the
 * normal clock for each robot loop, which these tests imitate by stopping it.
 */
class SensorClockTest {
    @BeforeEach
    void stopTheLoopClock() {
        assertTrue(HAL.initialize());
        RobotController.setTimeSource(() -> 0L);
    }

    @AfterEach
    void restoreTheLoopClock() {
        RobotController.setTimeSource(RobotController::getMonotonicTime);
    }

    @Test
    void odometrySamplesUseTheRealClockInSeconds() {
        double before = Timer.getMonotonicTimestamp();
        double sample = PhoenixOdometryThread.sampleClockSeconds();
        assertEquals(before, sample, 0.5);
        assertTrue(sample > 0.0);
    }

    @Test
    void timeSyncUsesTheSameClockAsOdometry() {
        var response =
                TimesyncResponse.createResponse(
                        new TimesyncRequestData(1, 0, 0, new Packet.Timestamp(0, 0)));
        double seconds =
                response.serverReceiveSeconds + response.serverReceiveNanoseconds / 1e9;
        assertEquals(PhoenixOdometryThread.sampleClockSeconds(), seconds, 0.5);
    }
}
