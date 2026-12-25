package com.marswars.swerve_lib;

import com.marswars.swerve_lib.module.ModuleType;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * A swerve subsystem on simulated devices. Test classes share it because its analog encoders can
 * only be created once per process. Set the static fields and tick it back to IDLE before use.
 */
public final class SharedTestSwerve {
    /** The field pose the swerve is told. */
    public static Pose2d pose = Pose2d.ZERO;

    /** The driver's POV hat. */
    public static Optional<Rotation2d> pov = Optional.empty();

    private static SwerveSubsystem instance;

    public static class TestSwerveConstants extends MwSwerveConstants {
        private final SwerveDriveConfig config =
                SwerveDriveConfig.builder()
                        .moduleType(ModuleType.getModuleType("MK4I-L2"))
                        .wheelRadius(0.05)
                        .speedAt12V(5.0)
                        .frontLeft(1, 2, 0, new Translation2d(0.3, 0.3))
                        .frontRight(3, 4, 1, new Translation2d(0.3, -0.3))
                        .backLeft(5, 6, 2, new Translation2d(-0.3, 0.3))
                        .backRight(7, 8, 3, new Translation2d(-0.3, -0.3))
                        .build();

        @Override
        public SwerveDriveConfig getDriveConfig() {
            return config;
        }
    }

    /** Named like a robot's own subsystem, so it logs under Subsystem/Swerve/. */
    public static class SwerveSubsystem extends MwSwerveSubsystem<TestSwerveConstants> {
        private SwerveSubsystem() {
            super(
                    new TestSwerveConstants(),
                    () -> pose,
                    new SwerveDriverInputs(() -> 0.0, () -> 0.0, () -> 0.0, () -> pov));
        }
    }

    /** The HAL must be initialized first. */
    public static SwerveSubsystem get() {
        if (instance == null) {
            instance = new SwerveSubsystem();
        }
        return instance;
    }

    private SharedTestSwerve() {}
}
