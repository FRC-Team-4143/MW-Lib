package com.marswars.trajgen;

import java.util.function.BooleanSupplier;
import org.wpilib.math.optimization.Problem;
import org.wpilib.math.optimization.solver.ExitStatus;
import org.wpilib.math.optimization.solver.Options;

/**
 * Runs a Sleipnir problem so that it can never hang: it stops at a time limit, at an iteration
 * limit, or when the caller cancels, and it reports which.
 */
public final class SleipnirSolve {
    private SleipnirSolve() {}

    /**
     * How a run ended.
     *
     * @param status the outcome robot code acts on
     * @param exit_status Sleipnir's own, more detailed status, for the log
     * @param solve_time_sec wall-clock time spent, seconds
     * @param iterations solver iterations used
     */
    public record Outcome(
            SolveStatus status, ExitStatus exit_status, double solve_time_sec, int iterations) {}

    /**
     * Solves {@code problem} on the calling thread.
     *
     * <p>Cancellation is per solve, not global: {@code cancelled} is checked once per solver
     * iteration, so a cancel takes effect after the iteration in progress.
     *
     * @param problem a fully built problem (variables, cost, constraints, initial guess)
     * @param timeout_sec give up after this long
     * @param max_iterations give up after this many iterations
     * @param cancelled turns true to stop early
     */
    public static Outcome run(
            Problem problem, double timeout_sec, int max_iterations, BooleanSupplier cancelled) {
        int[] iterations = {0};
        problem.addCallback(
                info -> {
                    iterations[0] = info.iteration + 1;
                    return cancelled.getAsBoolean();
                });
        Options options =
                new Options().withTimeout(timeout_sec).withMaxIterations(max_iterations);

        long start_ns = System.nanoTime();
        ExitStatus exit_status = problem.solve(options);
        double solve_time_sec = (System.nanoTime() - start_ns) * 1e-9;

        return new Outcome(
                SolveStatus.from(exit_status), exit_status, solve_time_sec, iterations[0]);
    }
}
