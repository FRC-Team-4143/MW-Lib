package com.marswars.trajgen;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.ArrayList;
import java.util.List;

/** Turns solver output into the Choreo trajectory type the swerve follower already drives. */
public final class ChoreoTrajectoryConverter {
    private ChoreoTrajectoryConverter() {}

    /**
     * Builds a Choreo trajectory from a solution. Sample times are the running sum of {@code dt},
     * starting at 0. The trajectory has no splits and no event markers.
     *
     * @param name name for the trajectory, used in logs
     * @param solution the solver's answer
     */
    public static Trajectory<SwerveSample> toTrajectory(String name, TrajectorySolution solution) {
        int count = solution.sampleCount();
        List<SwerveSample> samples = new ArrayList<>(count);
        double t = 0.0;
        for (int i = 0; i < count; i++) {
            samples.add(
                    new SwerveSample(
                            t,
                            solution.x[i],
                            solution.y[i],
                            Math.atan2(solution.sin_heading[i], solution.cos_heading[i]),
                            solution.vx[i],
                            solution.vy[i],
                            solution.omega[i],
                            solution.ax[i],
                            solution.ay[i],
                            solution.alpha[i],
                            solution.module_fx[i].clone(),
                            solution.module_fy[i].clone()));
            t += solution.dt[i];
        }
        return new Trajectory<>(name, samples, List.of(), List.of());
    }
}
