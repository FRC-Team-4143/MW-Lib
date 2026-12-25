package com.marswars.swerve_lib;

import static org.junit.jupiter.api.Assertions.*;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.marswars.auto.ChoreoTrajectory;
import org.wpilib.driverstation.internal.DriverStationBackend;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Exercises the {@link MwSwerveSubsystem} state machine against real (simulated) Phoenix devices.
 * One subsystem is shared by every test (see {@link SharedTestSwerve}); each test drives it back to
 * IDLE first.
 */
class MwSwerveSubsystemTest {

  private static SharedTestSwerve.SwerveSubsystem swerve;

  @BeforeAll
  static void setUp() {
    assertTrue(HAL.initialize());
    SimHooks.pauseTiming();
    swerve = SharedTestSwerve.get();
  }

  @AfterAll
  static void tearDown() {
    setEnabled(false);
    SimHooks.resumeTiming();
  }

  @BeforeEach
  void resetToIdle() {
    SharedTestSwerve.pose = Pose2d.ZERO;
    SharedTestSwerve.pov = Optional.empty();
    setEnabled(false);
    swerve.setOperatorForwardDirection(OperatorPerspective.BLUE_ALLIANCE);
    tick(SwerveStates.IDLE);
  }

  private static void tick(SwerveStates wanted) {
    swerve.setWantedState(wanted);
    swerve.update(0.0);
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setDsAttached(enabled);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
    DriverStationBackend.refreshData();
  }

  /** Runs a few full enabled loops, mechanism included, and returns the speeds the modules were told to drive at. */
  private static ChassisVelocities commandedSpeeds(SwerveStates wanted) {
    setEnabled(true);
    for (int i = 0; i < 3; i++) {
      SimHooks.stepTiming(0.02);
      swerve.getIos().forEach(io -> io.readInputs(0.0));
      tick(wanted);
      swerve.getIos().forEach(io -> io.writeOutputs(0.0));
    }
    swerve.getIos().forEach(io -> io.readInputs(0.0));
    return new SwerveDriveKinematics(
            new Translation2d(0.3, 0.3),
            new Translation2d(0.3, -0.3),
            new Translation2d(-0.3, 0.3),
            new Translation2d(-0.3, -0.3))
        .toChassisVelocities(swerve.getSetpointModuleStates());
  }

  /** A stationary 2 s trajectory at the origin, so the look-ahead pause never triggers. */
  private static ChoreoTrajectory stationaryTrajectory() {
    var samples =
        List.of(
            new SwerveSample(0, 0, 0, 0, 0, 0, 0, 0, 0, 0, new double[4], new double[4]),
            new SwerveSample(2, 0, 0, 0, 0, 0, 0, 0, 0, 0, new double[4], new double[4]));
    return new ChoreoTrajectory(new Trajectory<>("still", samples, List.of(), List.of()), false);
  }

  @Test
  void crawlVariantPreservesFrameAndRotationLock() {
    assertEquals(
        SwerveStates.CRAWL_FIELD_CENTRIC,
        MwSwerveSubsystem.crawlVariantOf(SwerveStates.FIELD_CENTRIC));
    assertEquals(
        SwerveStates.CRAWL_FIELD_CENTRIC_ROTATION_LOCK,
        MwSwerveSubsystem.crawlVariantOf(SwerveStates.FIELD_CENTRIC_ROTATION_LOCK));
    assertEquals(
        SwerveStates.CRAWL_ROBOT_CENTRIC_ROTATION_LOCK,
        MwSwerveSubsystem.crawlVariantOf(SwerveStates.CHASSIS_SPEEDS_ROTATION_LOCK));
    assertEquals(
        SwerveStates.CRAWL_ROBOT_CENTRIC,
        MwSwerveSubsystem.crawlVariantOf(SwerveStates.CHOREO_PATH));
  }

  @Test
  void holdingPovForcesCrawl() {
    SharedTestSwerve.pov = Optional.of(Rotation2d.CCW_PI_2);
    tick(SwerveStates.FIELD_CENTRIC_ROTATION_LOCK);
    assertEquals(SwerveStates.CRAWL_FIELD_CENTRIC_ROTATION_LOCK, swerve.getSystemState());

    SharedTestSwerve.pov = Optional.empty();
    tick(SwerveStates.FIELD_CENTRIC_ROTATION_LOCK);
    assertEquals(SwerveStates.FIELD_CENTRIC_ROTATION_LOCK, swerve.getSystemState());
  }

  @Test
  void idleCommandsZeroSpeeds() {
    swerve.setDesiredChassisSpeed(new org.wpilib.math.kinematics.ChassisVelocities(1, 1, 1));
    tick(SwerveStates.IDLE);
    var speeds = swerve.getDesiredChassisSpeeds();
    assertEquals(0.0, speeds.vx, 1e-9);
    assertEquals(0.0, speeds.vy, 1e-9);
    assertEquals(0.0, speeds.omega, 1e-9);
  }

  @Test
  void choreoTimerRestartsOnlyWhenEnteringFromNonChoreoState() {
    swerve.setDesiredChoreoTrajectory(stationaryTrajectory());
    tick(SwerveStates.CHOREO_PATH);
    SimHooks.stepTiming(0.5);
    tick(SwerveStates.CHOREO_PATH);
    assertTrue(swerve.hasChoreoTimeElapsed(0.4));

    // Switching between the two Choreo states keeps the timer running
    tick(SwerveStates.CHOREO_PATH_ROTATION_LOCK);
    assertEquals(SwerveStates.CHOREO_PATH_ROTATION_LOCK, swerve.getSystemState());
    assertTrue(swerve.hasChoreoTimeElapsed(0.4));

    // Leaving and re-entering restarts it
    tick(SwerveStates.IDLE);
    assertFalse(swerve.hasChoreoTimeElapsed(0.4));
    tick(SwerveStates.CHOREO_PATH);
    assertFalse(swerve.hasChoreoTimeElapsed(0.4));
  }

  @Test
  void requestedSpeedReachesTheWheels() {
    swerve.setDesiredChassisSpeed(new ChassisVelocities(2.0, 0.0, 0.0));
    ChassisVelocities speeds = commandedSpeeds(SwerveStates.CHASSIS_SPEEDS);
    assertEquals(2.0, speeds.vx, 1e-3);
    assertEquals(0.0, speeds.vy, 1e-3);
  }

  @Test
  void wheelsAreLimitedToTheSpeedAt12Volts() {
    swerve.setDesiredChassisSpeed(new ChassisVelocities(8.0, 0.0, 0.0));
    commandedSpeeds(SwerveStates.CHASSIS_SPEEDS);
    for (SwerveModuleVelocity state : swerve.getSetpointModuleStates()) {
      assertEquals(5.0, Math.abs(state.velocity), 1e-3);
    }
  }

  @Test
  void coastingRobotIsNotStationary() {
    swerve.setDesiredChassisSpeed(new ChassisVelocities(2.0, 0.0, 0.0));
    commandedSpeeds(SwerveStates.CHASSIS_SPEEDS);

    // The command drops to zero at once; the wheels are still turning
    swerve.setDesiredChassisSpeed(new ChassisVelocities());
    assertFalse(swerve.isChassisStationary());
  }

  @Test
  void tractorBeamDrivesTowardTargetForBothAlliances() {
    for (var perspective : OperatorPerspective.values()) {
      swerve.setOperatorForwardDirection(perspective);
      swerve.setDesiredTractorBeamPose(new Pose2d(3.0, 0.0, Rotation2d.ZERO));
      ChassisVelocities speeds = commandedSpeeds(SwerveStates.TRACTOR_BEAM);
      assertTrue(speeds.vx > 0.1, perspective + " drove at " + speeds);
    }
  }

  @Test
  void tractorBeamTurnLimitStaysOutOfRotationLock() {
    swerve.setDesiredRotationLock(Rotation2d.CCW_PI_2);
    double free = commandedSpeeds(SwerveStates.FIELD_CENTRIC_ROTATION_LOCK).omega;
    assertTrue(free > 0.5, "rotation lock turned at " + free);

    swerve.setDesiredTractorBeamPoseWithMaxAngVel(
        new Pose2d(0.0, 0.0, Rotation2d.CCW_PI_2), 0.2);
    // Wheels that haven't steered into place yet are slowed down, so it may be below the limit
    double limited = commandedSpeeds(SwerveStates.TRACTOR_BEAM).omega;
    assertTrue(limited > 0.0 && limited <= 0.2 + 1e-6, "tractor beam turned at " + limited);

    double after = commandedSpeeds(SwerveStates.FIELD_CENTRIC_ROTATION_LOCK).omega;
    assertEquals(free, after, 0.05);
  }

  @Test
  void tractorBeamDrivesTowardTarget() {
    // Default tractor beam gains are zero, so the output is the static-friction term alone
    swerve.setDesiredTractorBeamPose(new Pose2d(0.0, 2.0, Rotation2d.ZERO));
    tick(SwerveStates.TRACTOR_BEAM);
    var speeds = swerve.getDesiredChassisSpeeds();
    var constants = new SharedTestSwerve.TestSwerveConstants();
    double expected =
        constants.TRACTOR_BEAM_STATIC_FRICTION_CONSTANT * constants.MAX_TRANSLATION_RATE;
    assertEquals(0.0, speeds.vx, 1e-9);
    assertEquals(expected, speeds.vy, 1e-9);
    assertFalse(swerve.isAtTractorBeamSetpoint());

    SharedTestSwerve.pose = new Pose2d(0.0, 2.0, Rotation2d.ZERO);
    assertTrue(swerve.isAtTractorBeamSetpoint());
  }
}
