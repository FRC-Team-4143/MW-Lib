package com.marswars.trajgen;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.concurrent.CountDownLatch;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class TrajectoryGenerationServiceTest {
    private static SwerveTrajectoryProblem problem() {
        SwerveTrajectoryProblem problem =
                new SwerveTrajectoryProblem(
                        TrajGenTestSupport.spec(),
                        Pose2d.ZERO,
                        new Pose2d(3.0, 1.0, Rotation2d.CCW_90DEG));
        problem.timeout_sec = 2.0;
        return problem;
    }

    private static SwerveTrajectoryResult await(TrajectoryGenerationService.Request request)
            throws InterruptedException {
        long deadline = System.nanoTime() + TimeUnit.SECONDS.toNanos(5);
        while (!request.isDone()) {
            assertTrue(System.nanoTime() < deadline, "request never finished");
            Thread.sleep(1);
        }
        return request.poll().orElseThrow();
    }

    @Test
    void requestReturnsAtOnceAndTheResultArrivesLater() throws InterruptedException {
        try (TrajectoryGenerationService service =
                new TrajectoryGenerationService(new FakeTrajectoryGenerator(0.2))) {
            long start_ns = System.nanoTime();
            TrajectoryGenerationService.Request request = service.request(problem());
            double request_ms = (System.nanoTime() - start_ns) * 1e-6;

            // The robot loop has 20 ms; asking for a 200 ms solve must cost almost none of it.
            assertTrue(request_ms < 10.0, "request() took " + request_ms + " ms");
            assertFalse(request.isDone());
            assertTrue(request.poll().isEmpty());

            SwerveTrajectoryResult result = await(request);
            assertTrue(result.isOk(), result.detail());
            assertTrue(result.solve_time_sec() >= 0.2);
            assertTrue(request.elapsedSec() >= result.solve_time_sec());
            assertEquals(
                    3.0, result.trajectory().orElseThrow().getFinalPose(false).orElseThrow().getX(),
                    1e-9);
        }
    }

    @Test
    void pollingNeverBlocksWhileASolveRuns() throws InterruptedException {
        try (TrajectoryGenerationService service =
                new TrajectoryGenerationService(new FakeTrajectoryGenerator(0.2))) {
            TrajectoryGenerationService.Request request = service.request(problem());
            double worst_ms = 0.0;
            while (!request.isDone()) {
                long start_ns = System.nanoTime();
                request.poll();
                worst_ms = Math.max(worst_ms, (System.nanoTime() - start_ns) * 1e-6);
                Thread.sleep(1);
            }
            assertTrue(worst_ms < 5.0, "poll() took " + worst_ms + " ms");
        }
    }

    @Test
    void aNewRequestCancelsTheOldOne() throws InterruptedException {
        try (TrajectoryGenerationService service =
                new TrajectoryGenerationService(new FakeTrajectoryGenerator(1.0))) {
            TrajectoryGenerationService.Request first = service.request(problem());
            Thread.sleep(20); // let the first solve start
            long start_ns = System.nanoTime();
            TrajectoryGenerationService.Request second = service.request(problem());

            assertEquals(SolveStatus.CANCELLED, await(first).status());
            double cancel_sec = (System.nanoTime() - start_ns) * 1e-9;
            assertTrue(cancel_sec < 0.5, "the first solve stopped early, not after its full 1 s");
            assertTrue(await(second).isOk());
            assertEquals(first.id() + 1, second.id());
        }
    }

    @Test
    void aRequestCancelledBeforeItStartsNeverReachesTheSolver() throws InterruptedException {
        AtomicInteger solves = new AtomicInteger();
        CountDownLatch started = new CountDownLatch(1);
        CountDownLatch release = new CountDownLatch(1);
        SwerveTrajectoryGenerator blocking =
                (problem, cancelled) -> {
                    solves.incrementAndGet();
                    started.countDown();
                    try {
                        release.await();
                    } catch (InterruptedException e) {
                        Thread.currentThread().interrupt();
                    }
                    return SwerveTrajectoryResult.failure(SolveStatus.FAILED, "blocked", 0, 0);
                };
        try (TrajectoryGenerationService service = new TrajectoryGenerationService(blocking)) {
            TrajectoryGenerationService.Request first = service.request(problem());
            assertTrue(started.await(5, TimeUnit.SECONDS), "the first solve started");
            TrajectoryGenerationService.Request queued = service.request(problem());
            TrajectoryGenerationService.Request newest = service.request(problem());
            release.countDown();

            // The first ignored its cancel flag and reported FAILED: a replaced request is still
            // CANCELLED, so nobody acts on a stale answer.
            assertEquals(SolveStatus.CANCELLED, await(first).status());
            assertEquals(SolveStatus.CANCELLED, await(queued).status());
            assertEquals(SolveStatus.FAILED, await(newest).status());
            assertEquals(2, solves.get(), "the queued request was skipped");
        }
    }

    @Test
    void aCrashingSolverIsAFailedResultAndTheServiceKeepsWorking() throws InterruptedException {
        AtomicInteger calls = new AtomicInteger();
        FakeTrajectoryGenerator fake = new FakeTrajectoryGenerator(0.0);
        SwerveTrajectoryGenerator flaky =
                (problem, cancelled) -> {
                    if (calls.getAndIncrement() == 0) {
                        throw new IllegalStateException("boom");
                    }
                    return fake.solve(problem, cancelled);
                };
        try (TrajectoryGenerationService service = new TrajectoryGenerationService(flaky)) {
            SwerveTrajectoryResult crashed = await(service.request(problem()));
            assertEquals(SolveStatus.FAILED, crashed.status());
            assertTrue(crashed.detail().contains("boom"), crashed.detail());
            assertTrue(crashed.trajectory().isEmpty());

            assertTrue(await(service.request(problem())).isOk());
        }
    }

    @Test
    void aSolveLongerThanTheProblemAllowsTimesOut() throws InterruptedException {
        try (TrajectoryGenerationService service =
                new TrajectoryGenerationService(new FakeTrajectoryGenerator(5.0))) {
            SwerveTrajectoryProblem problem = problem();
            problem.timeout_sec = 0.05;

            SwerveTrajectoryResult result = await(service.request(problem));
            assertEquals(SolveStatus.TIMEOUT, result.status());
            assertTrue(result.solve_time_sec() < 1.0);
        }
    }
}
