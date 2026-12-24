package com.marswars.trajgen;

import org.littletonrobotics.junction.AutoLog;

/**
 * A finished trajectory solve, logged as an AdvantageKit input. On the robot the solver fills this
 * in; in replay it is read back from the log, so replay follows the path the robot actually got
 * without running the (slow, timing-dependent) solver again.
 */
@AutoLog
public class TrajGenInputs {
    /** Id of the request whose result arrived this loop, or 0 if none did. */
    public int finishedRequestId = 0;

    /** Name of the {@link SolveStatus}. */
    public String status = "";

    /** The solver's own description of the outcome. */
    public String detail = "";

    public double solveTimeSec = 0.0;
    public int iterations = 0;

    /** Trajectory name; empty when the solve produced no trajectory. */
    public String trajectoryName = "";

    /** Swerve modules per sample in the module force arrays. */
    public int moduleCount = 0;

    // One entry per trajectory sample; all empty when there is no trajectory.
    public double[] t = new double[0];
    public double[] x = new double[0];
    public double[] y = new double[0];
    public double[] heading = new double[0];
    public double[] vx = new double[0];
    public double[] vy = new double[0];
    public double[] omega = new double[0];
    public double[] ax = new double[0];
    public double[] ay = new double[0];
    public double[] alpha = new double[0];

    /** Module forces, flattened: index = sampleIndex * moduleCount + moduleIndex (newtons). */
    public double[] moduleFx = new double[0];

    public double[] moduleFy = new double[0];
}
