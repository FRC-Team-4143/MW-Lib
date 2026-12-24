package com.marswars.trajgen;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

class StraightLineSolutionTest {
    private static final Pose2d START = new Pose2d(1.0, 2.0, Rotation2d.fromDegrees(30.0));
    private static final Pose2d GOAL = new Pose2d(5.0, 5.0, Rotation2d.fromDegrees(120.0));

    private static Trajectory<SwerveSample> trajectory(Pose2d start, Pose2d goal, int samples) {
        SwerveTrajectoryProblem problem =
                new SwerveTrajectoryProblem(TrajGenTestSupport.spec(), start, goal);
        problem.sample_count = samples;
        return ChoreoTrajectoryConverter.toTrajectory(
                "test", StraightLineSolution.between(problem));
    }

    @Test
    void specLimitsComeFromTheWeakerOfMotorAndGrip() {
        SwerveDrivetrainSpec spec = TrajGenTestSupport.spec();
        assertEquals(5.0, spec.maxWheelSpeed(), 1e-9);
        // motor: 5 N·m / 0.05 m = 100 N; grip: 1.5 * 50 kg * g / 4 = 184 N
        assertEquals(100.0, spec.maxWheelForce(), 1e-9);
        spec.WHEEL_COF = 0.5; // grip: 61 N, now the weaker one
        assertEquals(0.5 * 50.0 * 9.80665 / 4.0, spec.maxWheelForce(), 1e-9);
        assertEquals(4, spec.bumperCorners().length);
    }

    @Test
    void startsAtTheStartAndStopsAtTheGoal() {
        Trajectory<SwerveSample> trajectory = trajectory(START, GOAL, 40);

        assertEquals(40, trajectory.samples().size());
        SwerveSample first = trajectory.samples().get(0);
        SwerveSample last = trajectory.samples().get(39);
        assertEquals(0.0, first.t, 1e-12);
        assertEquals(0.0, START.getTranslation().getDistance(first.getPose().getTranslation()), 1e-9);
        assertEquals(30.0, first.getPose().getRotation().getDegrees(), 1e-6);
        assertEquals(0.0, GOAL.getTranslation().getDistance(last.getPose().getTranslation()), 1e-9);
        assertEquals(120.0, last.getPose().getRotation().getDegrees(), 1e-6);
        assertEquals(0.0, Math.hypot(first.vx, first.vy), 1e-9);
        assertEquals(0.0, Math.hypot(last.vx, last.vy), 1e-9);
        assertEquals(last.t, trajectory.getTotalTime(), 1e-9);
    }

    @Test
    void staysWithinTheDrivetrainLimits() {
        Trajectory<SwerveSample> trajectory = trajectory(START, GOAL, 60);
        double max_accel = 4 * 100.0 / 50.0; // four wheels at 100 N pushing 50 kg

        double previous_t = -1.0;
        for (SwerveSample sample : trajectory.samples()) {
            assertTrue(sample.t > previous_t, "time always increases");
            previous_t = sample.t;
            assertTrue(Math.hypot(sample.vx, sample.vy) <= 5.0 + 1e-9, "under max speed");
            assertTrue(Math.hypot(sample.ax, sample.ay) <= max_accel + 1e-9, "under max accel");
            assertEquals(4, sample.moduleForcesX().length);
            double fx = 0.0;
            for (double f : sample.moduleForcesX()) {
                fx += f;
            }
            assertEquals(50.0 * sample.ax, fx, 1e-6, "module forces add up to m*a");
        }
        // 5 m at 8 m/s² never reaches 5 m/s for long; the whole move takes between 1.5 and 2.5 s
        assertTrue(trajectory.getTotalTime() > 1.5 && trajectory.getTotalTime() < 2.5);
    }

    @Test
    void velocityIsConsistentWithPosition() {
        Trajectory<SwerveSample> trajectory = trajectory(START, GOAL, 200);

        // Integrating the sampled velocity should land near the goal.
        double x = START.getX();
        double y = START.getY();
        for (int i = 0; i + 1 < trajectory.samples().size(); i++) {
            SwerveSample a = trajectory.samples().get(i);
            SwerveSample b = trajectory.samples().get(i + 1);
            x += 0.5 * (a.vx + b.vx) * (b.t - a.t);
            y += 0.5 * (a.vy + b.vy) * (b.t - a.t);
        }
        assertEquals(GOAL.getX(), x, 0.01);
        assertEquals(GOAL.getY(), y, 0.01);
    }

    @Test
    void aTurnInPlaceAndANoOpStillMakeValidTrajectories() {
        Trajectory<SwerveSample> turn =
                trajectory(START, new Pose2d(START.getTranslation(), Rotation2d.fromDegrees(-150)), 20);
        assertEquals(-150.0, turn.samples().get(19).getPose().getRotation().getDegrees(), 1e-6);
        assertTrue(turn.getTotalTime() > 0.0);

        Trajectory<SwerveSample> nowhere = trajectory(START, START, 20);
        for (SwerveSample sample : nowhere.samples()) {
            assertTrue(Double.isFinite(sample.x) && Double.isFinite(sample.vx), "no NaN");
            assertEquals(START.getX(), sample.x, 1e-9);
        }
    }
}
