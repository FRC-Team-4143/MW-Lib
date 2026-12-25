package com.marswars.trajgen;

import org.wpilib.math.optimization.solver.ExitStatus;

/** How a trajectory solve ended. Only {@link #OK} comes with a trajectory. */
public enum SolveStatus {
    /** Solved: the result holds a trajectory. */
    OK,
    /** Ran out of time or iterations. A simpler problem (fewer samples) might still solve. */
    TIMEOUT,
    /** The rules cannot all be obeyed, e.g. the goal is inside a keep-out zone. */
    INFEASIBLE,
    /** A newer request replaced this one before it finished. */
    CANCELLED,
    /** The solver broke down (bad initial guess, numerical trouble) or threw. */
    FAILED;

    /** Maps Sleipnir's exit status onto the handful of outcomes robot code cares about. */
    public static SolveStatus from(ExitStatus status) {
        return switch (status) {
            case SUCCESS -> OK;
            case TIMEOUT, MAX_ITERATIONS_EXCEEDED -> TIMEOUT;
            case LOCALLY_INFEASIBLE, GLOBALLY_INFEASIBLE, TOO_FEW_DOFS -> INFEASIBLE;
            case CALLBACK_REQUESTED_STOP -> CANCELLED;
            case FACTORIZATION_FAILED,
                    LINE_SEARCH_FAILED,
                    FEASIBILITY_RESTORATION_FAILED,
                    NONFINITE_INITIAL_GUESS,
                    DIVERGING_ITERATES ->
                    FAILED;
        };
    }
}
