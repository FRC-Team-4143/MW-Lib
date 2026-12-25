package com.marswars.trajgen;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * A straight line from start to goal with a speed-up, cruise, slow-down profile. No obstacles, no
 * optimization, and it always starts from rest.
 *
 * <p>Two uses: the answer {@link FakeTrajectoryGenerator} gives while the real solver is being
 * written, and a sensible first guess to hand the real solver.
 */
public final class StraightLineSolution {
    private StraightLineSolution() {}

    /** Used when the drivetrain spec has not been filled in. */
    private static final double FALLBACK_SPEED = 3.0;

    private static final double FALLBACK_ACCEL = 3.0;

    /** A turn in place is profiled as if this far from the center were travelling. */
    private static final double TURN_RADIUS = 0.4;

    public static TrajectorySolution between(SwerveTrajectoryProblem problem) {
        SwerveDrivetrainSpec spec = problem.drivetrain;
        int modules = spec.MODULE_TRANSLATIONS.length;
        int count = Math.max(problem.sample_count, 2);
        TrajectorySolution solution = new TrajectorySolution(count, modules);

        Translation2d delta = problem.goal.getTranslation().minus(problem.start.getTranslation());
        double length = delta.getNorm();
        double turn = problem.goal.getRotation().minus(problem.start.getRotation()).getRadians();
        double distance = Math.max(length, Math.abs(turn) * TURN_RADIUS);

        double max_speed = spec.maxWheelSpeed() > 0.0 ? spec.maxWheelSpeed() : FALLBACK_SPEED;
        double max_accel =
                modules > 0 && spec.MASS > 0.0 && spec.maxWheelForce() > 0.0
                        ? modules * spec.maxWheelForce() / spec.MASS
                        : FALLBACK_ACCEL;

        // Speed up for accel_time, cruise, slow down for accel_time. A short move never reaches
        // max_speed, so it is all speeding up and slowing down.
        double accel_time = Math.min(max_speed / max_accel, Math.sqrt(distance / max_accel));
        double peak_speed = max_accel * accel_time;
        double cruise_time =
                peak_speed > 0.0 ? (distance - peak_speed * accel_time) / peak_speed : 0.0;
        double total_time = 2.0 * accel_time + cruise_time;
        double dt = total_time / (count - 1);

        double ux = length > 1e-9 ? delta.getX() / length : 0.0;
        double uy = length > 1e-9 ? delta.getY() / length : 0.0;
        // Fraction of the path covered per meter of profile distance.
        double per_meter = distance > 1e-9 ? 1.0 / distance : 0.0;

        for (int i = 0; i < count; i++) {
            double t = i * dt;
            double position;
            double speed;
            double accel;
            if (t < accel_time) {
                accel = max_accel;
                speed = max_accel * t;
                position = 0.5 * max_accel * t * t;
            } else if (t <= accel_time + cruise_time) {
                accel = 0.0;
                speed = peak_speed;
                position = 0.5 * peak_speed * accel_time + peak_speed * (t - accel_time);
            } else {
                double remaining = Math.max(total_time - t, 0.0);
                accel = -max_accel;
                speed = max_accel * remaining;
                position = distance - 0.5 * max_accel * remaining * remaining;
            }
            if (i == count - 1) {
                // land exactly on the goal, stopped
                position = distance;
                speed = 0.0;
            }

            double fraction = position * per_meter;
            Rotation2d heading =
                    problem.start.getRotation().plus(Rotation2d.fromRadians(turn * fraction));

            solution.dt[i] = dt;
            solution.x[i] = problem.start.getX() + delta.getX() * fraction;
            solution.y[i] = problem.start.getY() + delta.getY() * fraction;
            solution.cos_heading[i] = heading.getCos();
            solution.sin_heading[i] = heading.getSin();
            solution.vx[i] = ux * length * per_meter * speed;
            solution.vy[i] = uy * length * per_meter * speed;
            solution.omega[i] = turn * per_meter * speed;
            solution.ax[i] = ux * length * per_meter * accel;
            solution.ay[i] = uy * length * per_meter * accel;
            solution.alpha[i] = turn * per_meter * accel;
            for (int m = 0; m < modules; m++) {
                solution.module_fx[i][m] = spec.MASS * solution.ax[i] / modules;
                solution.module_fy[i][m] = spec.MASS * solution.ay[i] / modules;
            }
        }
        return solution;
    }
}
