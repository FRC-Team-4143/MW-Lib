package com.marswars.trajgen;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class TrajGenInputsTest {
    private static SwerveTrajectoryProblem problem() {
        SwerveTrajectoryProblem problem =
                new SwerveTrajectoryProblem(
                        TrajGenTestSupport.spec(),
                        new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(10.0)),
                        new Pose2d(4.0, 3.0, Rotation2d.fromDegrees(-80.0)));
        problem.sample_count = 25;
        problem.timeout_sec = 2.0;
        return problem;
    }

    @Test
    void aTrajectorySurvivesTheTripThroughTheLogExactly() {
        Trajectory<SwerveSample> original =
                ChoreoTrajectoryConverter.toTrajectory(
                        "Generated", StraightLineSolution.between(problem()));
        TrajGenInputs inputs = new TrajGenInputs();

        TrajGenInputsCodec.write(7, SwerveTrajectoryResult.ok(original, 0.083, 31), inputs);
        SwerveTrajectoryResult rebuilt = TrajGenInputsCodec.read(inputs).orElseThrow();

        assertEquals(7, inputs.finishedRequestId);
        assertEquals(SolveStatus.OK, rebuilt.status());
        assertEquals(0.083, rebuilt.solve_time_sec());
        assertEquals(31, rebuilt.iterations());
        // Choreo's equals compares every sample field, module forces included, bit for bit.
        assertEquals(original, rebuilt.trajectory().orElseThrow());
        assertEquals(25 * 4, inputs.moduleFx.length);
    }

    @Test
    void aFailureCarriesItsReasonAndNoTrajectory() {
        TrajGenInputs inputs = new TrajGenInputs();
        // a stale trajectory from an earlier solve must not leak into a failure
        TrajGenInputsCodec.write(
                1,
                SwerveTrajectoryResult.ok(
                        ChoreoTrajectoryConverter.toTrajectory(
                                "old", StraightLineSolution.between(problem())),
                        0.1,
                        5),
                inputs);

        TrajGenInputsCodec.write(
                2,
                SwerveTrajectoryResult.failure(
                        SolveStatus.INFEASIBLE, "LOCALLY_INFEASIBLE", 0.02, 9),
                inputs);
        SwerveTrajectoryResult rebuilt = TrajGenInputsCodec.read(inputs).orElseThrow();

        assertEquals(SolveStatus.INFEASIBLE, rebuilt.status());
        assertEquals("LOCALLY_INFEASIBLE", rebuilt.detail());
        assertTrue(rebuilt.trajectory().isEmpty());
        assertEquals(0, inputs.t.length);
    }

    @Test
    void clearedInputsMeanNothingArrived() {
        TrajGenInputs inputs = new TrajGenInputs();
        assertTrue(TrajGenInputsCodec.read(inputs).isEmpty(), "fresh inputs");

        TrajGenInputsCodec.write(
                3, SwerveTrajectoryResult.failure(SolveStatus.TIMEOUT, "TIMEOUT", 0.15, 40), inputs);
        TrajGenInputsCodec.clear(inputs);
        assertTrue(TrajGenInputsCodec.read(inputs).isEmpty(), "cleared inputs");
    }

    @Test
    void theResultIsDeliveredOnExactlyOneLoop() throws InterruptedException {
        try (TrajectoryGenerationService service =
                new TrajectoryGenerationService(new FakeTrajectoryGenerator(0.05))) {
            LoggedTrajectoryGeneration logged =
                    new LoggedTrajectoryGeneration("Test/TrajGen", service);
            assertTrue(logged.update().isEmpty(), "nothing requested yet");

            logged.request(problem());
            assertTrue(logged.isSolving());

            int deliveries = 0;
            Optional<SwerveTrajectoryResult> delivered = Optional.empty();
            for (int loop = 0; loop < 100; loop++) { // 100 loops of 5 ms: ten times the solve
                Optional<SwerveTrajectoryResult> result = logged.update();
                if (result.isPresent()) {
                    deliveries++;
                    delivered = result;
                }
                Thread.sleep(5);
            }

            assertEquals(1, deliveries);
            assertTrue(delivered.orElseThrow().isOk());
            assertFalse(logged.isSolving());
            assertEquals(1, logged.lastFinishedRequestId());
        }
    }

    @Test
    void aCancelledRequestIsNeverDelivered() throws InterruptedException {
        try (TrajectoryGenerationService service =
                new TrajectoryGenerationService(new FakeTrajectoryGenerator(0.05))) {
            LoggedTrajectoryGeneration logged =
                    new LoggedTrajectoryGeneration("Test/TrajGen", service);
            logged.request(problem());
            logged.cancel();

            for (int loop = 0; loop < 40; loop++) {
                assertTrue(logged.update().isEmpty());
                Thread.sleep(5);
            }
        }
    }
}
