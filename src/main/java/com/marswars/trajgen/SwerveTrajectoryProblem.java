package com.marswars.trajgen;

import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * One request to the trajectory solver: drive this robot from {@link #start} to {@link #goal} as
 * fast as possible and stop there.
 *
 * <p>Build one per request and do not change it afterwards: the solver reads it on another thread.
 */
public class SwerveTrajectoryProblem {
    /** The drivetrain being planned for. */
    public final SwerveDrivetrainSpec drivetrain;

    /** Where the robot is now, field coordinates. */
    public final Pose2d start;

    /** Where the robot should end up, stopped, field coordinates. */
    public final Pose2d goal;

    /**
     * The robot's field-relative velocity at {@link #start}. Empty means the solver may pick any
     * starting velocity (TrajoptLib's behavior).
     */
    public Optional<ChassisVelocities> start_velocity = Optional.empty();

    /** How many samples the trajectory is cut into. More is smoother and slower to solve. */
    public int sample_count = 40;

    /** Areas the bumpers must stay out of. */
    public List<KeepOutCircle> keep_out_circles = List.of();

    /**
     * Poses between start and goal that the solver's first guess passes through, in order (the A*
     * route). Not constraints: the answer does not have to touch them. Empty means a straight line.
     */
    public List<Pose2d> initial_guess_points = List.of();

    /** Give up after this long, seconds. */
    public double timeout_sec = 0.15;

    /** Give up after this many solver iterations. */
    public int max_iterations = 500;

    public SwerveTrajectoryProblem(SwerveDrivetrainSpec drivetrain, Pose2d start, Pose2d goal) {
        this.drivetrain = drivetrain;
        this.start = start;
        this.goal = goal;
    }
}
