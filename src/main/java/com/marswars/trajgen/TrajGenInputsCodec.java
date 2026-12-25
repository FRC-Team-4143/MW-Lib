package com.marswars.trajgen;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

/** Copies a solve result into {@link TrajGenInputs} and builds it back out again. */
public final class TrajGenInputsCodec {
    private TrajGenInputsCodec() {}

    private static final double[] EMPTY = new double[0];

    /** Marks the inputs as "no result arrived this loop". */
    public static void clear(TrajGenInputs inputs) {
        inputs.finishedRequestId = 0;
        inputs.status = "";
        inputs.detail = "";
        inputs.solveTimeSec = 0.0;
        inputs.iterations = 0;
        clearTrajectory(inputs);
    }

    private static void clearTrajectory(TrajGenInputs inputs) {
        inputs.trajectoryName = "";
        inputs.moduleCount = 0;
        inputs.t = EMPTY;
        inputs.x = EMPTY;
        inputs.y = EMPTY;
        inputs.heading = EMPTY;
        inputs.vx = EMPTY;
        inputs.vy = EMPTY;
        inputs.omega = EMPTY;
        inputs.ax = EMPTY;
        inputs.ay = EMPTY;
        inputs.alpha = EMPTY;
        inputs.moduleFx = EMPTY;
        inputs.moduleFy = EMPTY;
    }

    /** Writes the result of request {@code request_id} into the inputs. */
    public static void write(int request_id, SwerveTrajectoryResult result, TrajGenInputs inputs) {
        inputs.finishedRequestId = request_id;
        inputs.status = result.status().name();
        inputs.detail = result.detail();
        inputs.solveTimeSec = result.solve_time_sec();
        inputs.iterations = result.iterations();

        if (result.trajectory().isEmpty()) {
            clearTrajectory(inputs);
            return;
        }
        Trajectory<SwerveSample> trajectory = result.trajectory().get();
        List<SwerveSample> samples = trajectory.samples();
        int count = samples.size();
        int modules = count > 0 ? samples.get(0).moduleForcesX().length : 0;

        inputs.trajectoryName = trajectory.name();
        inputs.moduleCount = modules;
        inputs.t = new double[count];
        inputs.x = new double[count];
        inputs.y = new double[count];
        inputs.heading = new double[count];
        inputs.vx = new double[count];
        inputs.vy = new double[count];
        inputs.omega = new double[count];
        inputs.ax = new double[count];
        inputs.ay = new double[count];
        inputs.alpha = new double[count];
        inputs.moduleFx = new double[count * modules];
        inputs.moduleFy = new double[count * modules];
        for (int i = 0; i < count; i++) {
            SwerveSample sample = samples.get(i);
            inputs.t[i] = sample.t;
            inputs.x[i] = sample.x;
            inputs.y[i] = sample.y;
            inputs.heading[i] = sample.heading;
            inputs.vx[i] = sample.vx;
            inputs.vy[i] = sample.vy;
            inputs.omega[i] = sample.omega;
            inputs.ax[i] = sample.ax;
            inputs.ay[i] = sample.ay;
            inputs.alpha[i] = sample.alpha;
            System.arraycopy(sample.moduleForcesX(), 0, inputs.moduleFx, i * modules, modules);
            System.arraycopy(sample.moduleForcesY(), 0, inputs.moduleFy, i * modules, modules);
        }
    }

    /**
     * Builds the result back from the inputs.
     *
     * @return the result that arrived this loop, or empty if none did
     */
    public static Optional<SwerveTrajectoryResult> read(TrajGenInputs inputs) {
        if (inputs.finishedRequestId == 0) {
            return Optional.empty();
        }
        SolveStatus status = SolveStatus.valueOf(inputs.status);
        if (status != SolveStatus.OK) {
            return Optional.of(
                    SwerveTrajectoryResult.failure(
                            status, inputs.detail, inputs.solveTimeSec, inputs.iterations));
        }
        int count = inputs.t.length;
        int modules = inputs.moduleCount;
        List<SwerveSample> samples = new ArrayList<>(count);
        for (int i = 0; i < count; i++) {
            double[] fx = new double[modules];
            double[] fy = new double[modules];
            System.arraycopy(inputs.moduleFx, i * modules, fx, 0, modules);
            System.arraycopy(inputs.moduleFy, i * modules, fy, 0, modules);
            samples.add(
                    new SwerveSample(
                            inputs.t[i],
                            inputs.x[i],
                            inputs.y[i],
                            inputs.heading[i],
                            inputs.vx[i],
                            inputs.vy[i],
                            inputs.omega[i],
                            inputs.ax[i],
                            inputs.ay[i],
                            inputs.alpha[i],
                            fx,
                            fy));
        }
        Trajectory<SwerveSample> trajectory =
                new Trajectory<>(inputs.trajectoryName, samples, List.of(), List.of());
        return Optional.of(
                new SwerveTrajectoryResult(
                        status,
                        Optional.of(trajectory),
                        inputs.detail,
                        inputs.solveTimeSec,
                        inputs.iterations));
    }
}
