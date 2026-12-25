package com.marswars.trajgen;

import java.util.function.BooleanSupplier;

/**
 * Turns a {@link SwerveTrajectoryProblem} into a trajectory. The real one is built on Sleipnir;
 * {@link FakeTrajectoryGenerator} stands in for it in tests and before the real one exists.
 *
 * <p>{@code solve} is slow (tens to hundreds of milliseconds), so never call it from the robot
 * loop: hand the problem to {@link TrajectoryGenerationService} instead.
 */
public interface SwerveTrajectoryGenerator {
    /**
     * Solves the problem on the calling thread.
     *
     * <p>Must return instead of throwing or hanging: obey the problem's timeout, and stop early
     * with {@link SolveStatus#CANCELLED} soon after {@code cancelled} turns true.
     *
     * @param problem what to solve
     * @param cancelled turns true when nobody wants this answer any more
     */
    SwerveTrajectoryResult solve(SwerveTrajectoryProblem problem, BooleanSupplier cancelled);
}
