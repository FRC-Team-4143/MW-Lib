package com.marswars.trajgen;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.autodiff.Variable;
import org.wpilib.math.optimization.Problem;
import org.wpilib.math.optimization.solver.ExitStatus;

/**
 * The smallest possible Sleipnir problem. If this passes, the solver's native library loads in
 * MW-Lib's tests, which every trajgen solver test depends on.
 */
class HelloSolverTest {
    @Test
    void minimizesAParabola() {
        try (Problem problem = new Problem()) {
            Variable x = problem.decisionVariable();
            Variable error = x.minus(3.0);
            problem.minimize(error.times(error));

            assertEquals(ExitStatus.SUCCESS, problem.solve());
            assertEquals(3.0, x.value(), 1e-6);
        }
    }
}
