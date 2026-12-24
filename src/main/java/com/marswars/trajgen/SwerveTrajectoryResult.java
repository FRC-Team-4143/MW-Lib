package com.marswars.trajgen;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.Optional;

/**
 * What came back from one solve.
 *
 * @param status how the solve ended
 * @param trajectory the path to follow; present only when status is {@link SolveStatus#OK}
 * @param detail the solver's own words for the outcome (Sleipnir's exit status, or an exception
 *     message), for the log
 * @param solve_time_sec wall-clock time spent solving, seconds
 * @param iterations solver iterations used
 */
public record SwerveTrajectoryResult(
        SolveStatus status,
        Optional<Trajectory<SwerveSample>> trajectory,
        String detail,
        double solve_time_sec,
        int iterations) {

    public static SwerveTrajectoryResult ok(
            Trajectory<SwerveSample> trajectory, double solve_time_sec, int iterations) {
        return new SwerveTrajectoryResult(
                SolveStatus.OK, Optional.of(trajectory), "SUCCESS", solve_time_sec, iterations);
    }

    public static SwerveTrajectoryResult failure(
            SolveStatus status, String detail, double solve_time_sec, int iterations) {
        if (status == SolveStatus.OK) {
            throw new IllegalArgumentException("OK is not a failure");
        }
        return new SwerveTrajectoryResult(
                status, Optional.empty(), detail, solve_time_sec, iterations);
    }

    public boolean isOk() {
        return status == SolveStatus.OK;
    }
}
