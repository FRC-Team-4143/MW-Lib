package com.marswars.proxy_server;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.marswars.proxy_server.TagSolutionPacket.TagSolutionData;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/** A camera pose used twice makes the pose estimator trust vision twice as much. */
class TagSolutionQueueTest {
    private static TagSolutionData solution(int second) {
        return new TagSolutionData(
                new Pose2d(second, 0.0, Rotation2d.ZERO),
                new ArrayList<>(List.of(second)),
                new Packet.Timestamp(second, 500_000_000),
                "cam");
    }

    @Test
    void eachSolutionIsReturnedOnce() {
        assertTrue(HAL.initialize());
        // Not started, so it opens no socket
        ProxyServerThread proxy = new ProxyServerThread();

        proxy.addTagSolution(solution(1));
        proxy.addTagSolution(solution(2));
        List<TagSolutionData> first = proxy.getLatestTagSolutions();
        assertEquals(2, first.size());
        assertEquals(1.5, first.get(0).timestamp.getSeconds(), 1e-6);
        assertEquals(List.of(2), first.get(1).detectedIds);

        assertEquals(List.of(), proxy.getLatestTagSolutions());

        proxy.addTagSolution(solution(3));
        assertEquals(1, proxy.getLatestTagSolutions().size());
    }
}
