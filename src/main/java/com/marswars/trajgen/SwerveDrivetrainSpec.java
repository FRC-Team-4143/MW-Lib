package com.marswars.trajgen;

import org.wpilib.math.geometry.Translation2d;

/**
 * The physical numbers the trajectory solver needs about a swerve drivetrain. Mirrors TrajoptLib's
 * {@code SwerveDrivetrain}. All values are SI (meters, kilograms, radians, newton-meters).
 *
 * <p>Plain fields, like every other MW-Lib constants class: a robot's constants build one of these
 * and assign the fields.
 */
public class SwerveDrivetrainSpec {
    /** Robot mass with bumpers and battery, kg. */
    public double MASS = 0.0;

    /** Moment of inertia about the vertical axis through the robot center, kg·m². */
    public double MOI = 0.0;

    /** Wheel radius, m. */
    public double WHEEL_RADIUS = 0.0;

    /** Fastest the wheel can spin (after gearing), rad/s. */
    public double MAX_WHEEL_ANGULAR_VELOCITY = 0.0;

    /** Most torque the drive motor delivers at the wheel (after gearing), N·m. */
    public double MAX_WHEEL_TORQUE = 0.0;

    /** Coefficient of friction between the wheel tread and the carpet. */
    public double WHEEL_COF = 0.0;

    /** Module positions relative to the robot center, +x forward and +y left, m. */
    public Translation2d[] MODULE_TRANSLATIONS = new Translation2d[0];

    /** Distance from the robot center to the outside of the front bumper, m. */
    public double BUMPER_FRONT = 0.0;

    /** Distance from the robot center to the outside of the back bumper, m. */
    public double BUMPER_BACK = 0.0;

    /** Distance from the robot center to the outside of the left bumper, m. */
    public double BUMPER_LEFT = 0.0;

    /** Distance from the robot center to the outside of the right bumper, m. */
    public double BUMPER_RIGHT = 0.0;

    /** Fastest a wheel can move along the floor, m/s. */
    public double maxWheelSpeed() {
        return WHEEL_RADIUS * MAX_WHEEL_ANGULAR_VELOCITY;
    }

    /**
     * Hardest one wheel can push, N: the weaker of what the motor can deliver and what the tire can
     * grip before slipping. Assumes the weight is shared equally by the modules.
     */
    public double maxWheelForce() {
        double motor_limit = MAX_WHEEL_TORQUE / WHEEL_RADIUS;
        double grip_limit = WHEEL_COF * MASS * 9.80665 / MODULE_TRANSLATIONS.length;
        return Math.min(motor_limit, grip_limit);
    }

    /** The four bumper corners relative to the robot center: FL, FR, BR, BL. */
    public Translation2d[] bumperCorners() {
        return new Translation2d[] {
            new Translation2d(BUMPER_FRONT, BUMPER_LEFT),
            new Translation2d(BUMPER_FRONT, -BUMPER_RIGHT),
            new Translation2d(-BUMPER_BACK, -BUMPER_RIGHT),
            new Translation2d(-BUMPER_BACK, BUMPER_LEFT),
        };
    }
}
