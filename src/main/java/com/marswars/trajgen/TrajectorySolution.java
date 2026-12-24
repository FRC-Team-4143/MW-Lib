package com.marswars.trajgen;

/**
 * The solver's raw answer: one entry per sample in every array. {@link ChoreoTrajectoryConverter}
 * turns it into a Choreo trajectory.
 *
 * <p>Heading is kept as a cos/sin pair, as the solver does (TrajoptLib's trick to avoid angle
 * wrap-around). Positions are field-relative meters, velocities m/s and rad/s, accelerations m/s²
 * and rad/s², forces newtons in field coordinates.
 */
public class TrajectorySolution {
    /** Time from each sample to the next, seconds. The last entry is unused. */
    public final double[] dt;

    public final double[] x;
    public final double[] y;
    public final double[] cos_heading;
    public final double[] sin_heading;
    public final double[] vx;
    public final double[] vy;
    public final double[] omega;
    public final double[] ax;
    public final double[] ay;
    public final double[] alpha;

    /** Force of each module at each sample: {@code [sample][module]}. */
    public final double[][] module_fx;

    public final double[][] module_fy;

    /** Allocates a zeroed solution. */
    public TrajectorySolution(int sample_count, int module_count) {
        dt = new double[sample_count];
        x = new double[sample_count];
        y = new double[sample_count];
        cos_heading = new double[sample_count];
        sin_heading = new double[sample_count];
        vx = new double[sample_count];
        vy = new double[sample_count];
        omega = new double[sample_count];
        ax = new double[sample_count];
        ay = new double[sample_count];
        alpha = new double[sample_count];
        module_fx = new double[sample_count][module_count];
        module_fy = new double[sample_count][module_count];
    }

    public int sampleCount() {
        return x.length;
    }
}
