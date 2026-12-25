package com.marswars.trajgen;

import org.wpilib.math.geometry.Translation2d;

final class TrajGenTestSupport {
    private TrajGenTestSupport() {}

    /** A square-ish 4-module robot with round numbers. Max wheel force 100 N, max speed 5 m/s. */
    static SwerveDrivetrainSpec spec() {
        SwerveDrivetrainSpec spec = new SwerveDrivetrainSpec();
        spec.MASS = 50.0;
        spec.MOI = 5.0;
        spec.WHEEL_RADIUS = 0.05;
        spec.MAX_WHEEL_ANGULAR_VELOCITY = 100.0;
        spec.MAX_WHEEL_TORQUE = 5.0;
        spec.WHEEL_COF = 1.5;
        spec.MODULE_TRANSLATIONS =
                new Translation2d[] {
                    new Translation2d(0.3, 0.3),
                    new Translation2d(0.3, -0.3),
                    new Translation2d(-0.3, 0.3),
                    new Translation2d(-0.3, -0.3),
                };
        spec.BUMPER_FRONT = 0.45;
        spec.BUMPER_BACK = 0.45;
        spec.BUMPER_LEFT = 0.4;
        spec.BUMPER_RIGHT = 0.4;
        return spec;
    }
}
