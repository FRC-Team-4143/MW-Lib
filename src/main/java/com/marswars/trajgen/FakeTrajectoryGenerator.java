package com.marswars.trajgen;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.function.BooleanSupplier;
import java.util.function.Function;

/**
 * A stand-in solver: waits a while, as a real solve would, then answers with a straight line (or
 * with whatever trajectory it was given). Lets the robot-side handoff be built and tested before
 * the real solver exists, and makes slow or failing solves easy to reproduce.
 */
public class FakeTrajectoryGenerator implements SwerveTrajectoryGenerator {
    private final double solve_time_sec_;
    private final Function<SwerveTrajectoryProblem, Trajectory<SwerveSample>> answer_;

    /** Answers with a straight line from start to goal after pretending to think. */
    public FakeTrajectoryGenerator(double solve_time_sec) {
        this(
                solve_time_sec,
                problem ->
                        ChoreoTrajectoryConverter.toTrajectory(
                                "FakeGenerated", StraightLineSolution.between(problem)));
    }

    /**
     * Answers with a trajectory of your choosing, e.g. one loaded from a Choreo file.
     *
     * @param solve_time_sec how long each "solve" takes
     * @param answer builds the trajectory for a problem
     */
    public FakeTrajectoryGenerator(
            double solve_time_sec,
            Function<SwerveTrajectoryProblem, Trajectory<SwerveSample>> answer) {
        solve_time_sec_ = solve_time_sec;
        answer_ = answer;
    }

    @Override
    public SwerveTrajectoryResult solve(
            SwerveTrajectoryProblem problem, BooleanSupplier cancelled) {
        long start_ns = System.nanoTime();
        double think_sec = Math.min(solve_time_sec_, problem.timeout_sec);
        while (elapsedSec(start_ns) < think_sec) {
            if (cancelled.getAsBoolean()) {
                return SwerveTrajectoryResult.failure(
                        SolveStatus.CANCELLED, "cancelled", elapsedSec(start_ns), 0);
            }
            try {
                Thread.sleep(1);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return SwerveTrajectoryResult.failure(
                        SolveStatus.CANCELLED, "interrupted", elapsedSec(start_ns), 0);
            }
        }
        if (solve_time_sec_ > problem.timeout_sec) {
            return SwerveTrajectoryResult.failure(
                    SolveStatus.TIMEOUT, "fake solve timed out", elapsedSec(start_ns), 0);
        }
        return SwerveTrajectoryResult.ok(answer_.apply(problem), elapsedSec(start_ns), 0);
    }

    private static double elapsedSec(long start_ns) {
        return (System.nanoTime() - start_ns) * 1e-9;
    }
}
