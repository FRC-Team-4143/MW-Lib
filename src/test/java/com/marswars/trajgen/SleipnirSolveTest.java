package com.marswars.trajgen;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.autodiff.Variable;
import org.wpilib.math.optimization.Constraints;
import org.wpilib.math.optimization.Problem;
import org.wpilib.math.optimization.solver.ExitStatus;

class SleipnirSolveTest {
    /** A long chain of Rosenbrock valleys: nonlinear, and far too big to finish in a blink. */
    private static Problem slowProblem() {
        Problem problem = new Problem();
        Variable previous = problem.decisionVariable();
        previous.setValue(-1.2);
        Variable cost = new Variable(0.0);
        for (int i = 0; i < 400; i++) {
            Variable next = problem.decisionVariable();
            next.setValue(1.0);
            Variable valley = next.minus(previous.times(previous));
            Variable offset = previous.unaryMinus().plus(1.0);
            cost = cost.plus(valley.times(valley).times(100.0)).plus(offset.times(offset));
            previous = next;
        }
        problem.minimize(cost);
        return problem;
    }

    @Test
    void aSolvableProblemIsOk() {
        try (Problem problem = new Problem()) {
            Variable x = problem.decisionVariable();
            problem.minimize(x.minus(3.0).times(x.minus(3.0)));

            SleipnirSolve.Outcome outcome = SleipnirSolve.run(problem, 1.0, 100, () -> false);

            assertEquals(SolveStatus.OK, outcome.status());
            assertEquals(ExitStatus.SUCCESS, outcome.exit_status());
            assertEquals(3.0, x.value(), 1e-6);
            assertTrue(outcome.iterations() > 0, "iterations were counted");
            assertTrue(outcome.solve_time_sec() > 0.0, "time was measured");
        }
    }

    @Test
    void contradictoryRulesAreInfeasible() {
        try (Problem problem = new Problem()) {
            Variable x = problem.decisionVariable();
            problem.minimize(x.times(x));
            problem.subjectTo(Constraints.ge(x, 1.0));
            problem.subjectTo(Constraints.le(x, 0.0));

            SleipnirSolve.Outcome outcome = SleipnirSolve.run(problem, 1.0, 500, () -> false);

            assertEquals(SolveStatus.INFEASIBLE, outcome.status(), outcome.exit_status().name());
            assertTrue(outcome.solve_time_sec() < 1.0, "reported quickly, not at the timeout");
        }
    }

    @Test
    void aOneMillisecondLimitTimesOut() {
        try (Problem problem = slowProblem()) {
            SleipnirSolve.Outcome outcome = SleipnirSolve.run(problem, 0.001, 100000, () -> false);

            assertEquals(SolveStatus.TIMEOUT, outcome.status(), outcome.exit_status().name());
            assertEquals(ExitStatus.TIMEOUT, outcome.exit_status());
            assertTrue(outcome.solve_time_sec() < 0.5, "stopped near the limit");
        }
    }

    @Test
    void anIterationLimitTimesOut() {
        try (Problem problem = slowProblem()) {
            SleipnirSolve.Outcome outcome = SleipnirSolve.run(problem, 10.0, 2, () -> false);

            assertEquals(SolveStatus.TIMEOUT, outcome.status(), outcome.exit_status().name());
            assertEquals(ExitStatus.MAX_ITERATIONS_EXCEEDED, outcome.exit_status());
        }
    }

    @Test
    void cancellingStopsTheSolve() {
        try (Problem problem = slowProblem()) {
            SleipnirSolve.Outcome outcome = SleipnirSolve.run(problem, 10.0, 100000, () -> true);

            assertEquals(SolveStatus.CANCELLED, outcome.status(), outcome.exit_status().name());
            assertEquals(1, outcome.iterations(), "stopped at the first check");
        }
    }

    @Test
    void everySleipnirStatusMapsToAnOutcome() {
        for (ExitStatus status : ExitStatus.values()) {
            SolveStatus.from(status); // the switch is exhaustive: this must not throw
        }
        assertEquals(SolveStatus.OK, SolveStatus.from(ExitStatus.SUCCESS));
        assertEquals(SolveStatus.INFEASIBLE, SolveStatus.from(ExitStatus.GLOBALLY_INFEASIBLE));
        assertEquals(SolveStatus.FAILED, SolveStatus.from(ExitStatus.DIVERGING_ITERATES));
    }
}
