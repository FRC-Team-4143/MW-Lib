package com.marswars.logging;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.system.RobotController;

/** Timers must run while AdvantageKit holds the loop clock still, which these tests imitate. */
class MwLogTimingTest {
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
    void timersMeasureRealMilliseconds() throws InterruptedException {
        MwLog.time("TestMs");
        Thread.sleep(20);
        double elapsed = MwLog.takeElapsedMillis("TestMs");
        assertTrue(elapsed >= 15.0 && elapsed < 2000.0, "measured " + elapsed + " ms");
    }

    @Test
    void timerThatWasNeverStartedLogsNothing() {
        assertEquals(Double.NaN, MwLog.takeElapsedMillis("NeverStartedMs"));
    }
}
