package com.marswars.swerve_lib;

import org.wpilib.driverstation.MatchState;
import static org.wpilib.units.Units.Degrees;
import static org.wpilib.units.Units.Meters;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.Radians;
import static org.wpilib.units.Units.Seconds;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;

import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import com.marswars.auto.ChoreoEventTracker;
import com.marswars.auto.ChoreoTrajectory;
import com.marswars.logging.MwLog;
import com.marswars.subsystem.MwSubsystem;
import com.marswars.subsystem.SubsystemIoBase;
import com.marswars.swerve_lib.ChassisRequest.XPositiveReference;
import com.marswars.swerve_lib.module.Module.DriveControlMode;
import com.marswars.swerve_lib.module.Module.SteerControlMode;
import com.marswars.util.DynamicSlewRateLimiter;
import com.marswars.util.TunablePid;

import org.wpilib.math.util.MathUtil;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.util.UnitConversions;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;

import java.util.Arrays;
import java.util.List;
import java.util.Optional;
import java.util.function.Supplier;

/**
 * Generic swerve drive subsystem: teleop (field/robot centric), crawl, rotation lock, Choreo path
 * following, tractor beam, brake and tuning states on top of {@link SwerveMech}.
 *
 * <p>Robots extend this with their own {@code SwerveSubsystem} (keeping the class name so the
 * logging keys stay {@code Subsystem/Swerve/...}), supply the robot pose and driver inputs, and own
 * the singleton. Holding the driver POV forces the matching crawl state; override {@link
 * #remapWantedState(SwerveStates)} to change that policy.
 *
 * @param <C> the robot's swerve constants type
 */
public abstract class MwSwerveSubsystem<C extends MwSwerveConstants>
        extends MwSubsystem<SwerveStates, C> {

    // External inputs
    private final Supplier<Pose2d> pose_supplier_;
    private final SwerveDriverInputs driver_inputs_;

    // Choreo path following
    private Trajectory<SwerveSample> desired_choreo_traj_;
    private final Timer choreo_timer_ = new Timer();
    private Optional<SwerveSample> choreo_sample_to_apply_;
    private final ChoreoEventTracker choreo_event_tracker_;
    private final PIDController choreo_x_controller_ =
            new PIDController(
                    CONSTANTS.CHOREO_TRANSLATION_CONTROLLER_KP,
                    CONSTANTS.CHOREO_TRANSLATION_CONTROLLER_KI,
                    CONSTANTS.CHOREO_TRANSLATION_CONTROLLER_KD);
    private final PIDController choreo_y_controller_ =
            new PIDController(
                    CONSTANTS.CHOREO_TRANSLATION_CONTROLLER_KP,
                    CONSTANTS.CHOREO_TRANSLATION_CONTROLLER_KI,
                    CONSTANTS.CHOREO_TRANSLATION_CONTROLLER_KD);
    private final PIDController choreo_theta_controller_ =
            new PIDController(
                    CONSTANTS.CHOREO_THETA_CONTROLLER_KP,
                    CONSTANTS.CHOREO_THETA_CONTROLLER_KI,
                    CONSTANTS.CHOREO_THETA_CONTROLLER_KD);

    // Tractor beam
    private Pose2d desired_tractor_beam_pose_ = new Pose2d();
    private double max_lin_vel_for_tractor_beam_;
    private double max_ang_vel_for_tractor_beam_; // 0 means no limit
    private final PIDController tractor_beam_controller_ =
            new PIDController(
                    CONSTANTS.TRACTOR_BEAM_CONTROLLER_KP,
                    CONSTANTS.TRACTOR_BEAM_CONTROLLER_KI,
                    CONSTANTS.TRACTOR_BEAM_CONTROLLER_KD);
    // Rotation lock and commanded speeds
    private Rotation2d desired_rotation_lock_rot_ = new Rotation2d();
    private Translation2d desired_rotation_lock_cor_ = new Translation2d();
    private double desired_rotation_lock_feedforward_ = 0.0;
    private ChassisVelocities desired_chassis_speeds_ = new ChassisVelocities();

    // Teleop smoothing and scaling
    private double tele_op_velocity_scalar_ = 1.0;
    private double tele_op_velocity_rl_scalar_ = 1.0;
    private final DynamicSlewRateLimiter x_tele_op_velocity_slew_limiter_ =
            new DynamicSlewRateLimiter(CONSTANTS.MAX_TRANSLATION_ACCEL);
    private final DynamicSlewRateLimiter y_tele_op_velocity_slew_limiter_ =
            new DynamicSlewRateLimiter(CONSTANTS.MAX_TRANSLATION_ACCEL);

    // IO
    private final SwerveMech swerve_mech_;
    private Rotation2d operator_forward_direction_ = OperatorPerspective.BLUE_ALLIANCE.heading;

    // Chassis requests
    private final ChassisRequest.FieldCentric field_centric_request_;
    private final ChassisRequest.RobotCentric robot_centric_request_;
    private final ChassisRequest.FieldCentricFacingAngle choreo_rotation_lock_request_;
    private final ChassisRequest.FieldCentricFacingAngle field_centric_rotation_lock_request_;
    private final ChassisRequest.FieldCentricFacingAngle tractor_beam_request_;
    private final ChassisRequest.RobotCentricFacingAngle robot_centric_rotation_lock_request_;
    private final ChassisRequest.ApplyFieldSpeeds field_speeds_request_;
    private final ChassisRequest.ApplyChassisSpeeds chassis_speeds_request_;
    private final ChassisRequest.SwerveDriveBrake brake_request_;

    // Shared by every rotation-lock request so tuning and isAtDesiredRotation see one controller
    private final PhoenixPIDController heading_controller_;

    /**
     * Creates the swerve subsystem and its {@link SwerveMech}.
     *
     * @param constants the robot's swerve constants
     * @param pose_supplier the robot's field pose (typically the localization estimate). Called
     *     lazily, so it may reference subsystems constructed after this one.
     * @param driver_inputs the driver joystick inputs used by the teleop and crawl states
     */
    protected MwSwerveSubsystem(
            C constants, Supplier<Pose2d> pose_supplier, SwerveDriverInputs driver_inputs) {
        super(SwerveStates.IDLE, constants);
        pose_supplier_ = pose_supplier;
        driver_inputs_ = driver_inputs;

        swerve_mech_ = new SwerveMech(getSubsystemKey(), CONSTANTS.getDriveConfig());

        heading_controller_ =
                new PhoenixPIDController(
                        CONSTANTS.HEADING_CONTROLLER_KP,
                        CONSTANTS.HEADING_CONTROLLER_KI,
                        CONSTANTS.HEADING_CONTROLLER_KD);

        choreo_event_tracker_ =
                new ChoreoEventTracker(getSubsystemKey() + "Choreo/Events/", pose_supplier_);
        choreo_theta_controller_.enableContinuousInput(-Math.PI, Math.PI);

        // Drive mode requests
        field_centric_request_ =
                new ChassisRequest.FieldCentric()
                        .withDriveRequestType(DriveControlMode.OPEN_LOOP)
                        .withSteerRequestType(SteerControlMode.CLOSED_LOOP)
                        .withDeadband(CONSTANTS.MAX_TRANSLATION_RATE * 0.01)
                        .withRotationalDeadband(CONSTANTS.MAX_ANGULAR_RATE * 0.01)
                        .withXPositiveReference(XPositiveReference.OperatorPerspective);
        robot_centric_request_ =
                new ChassisRequest.RobotCentric()
                        .withDriveRequestType(DriveControlMode.OPEN_LOOP)
                        .withSteerRequestType(SteerControlMode.CLOSED_LOOP)
                        .withDeadband(CONSTANTS.MAX_TRANSLATION_RATE * 0.01)
                        .withRotationalDeadband(CONSTANTS.MAX_ANGULAR_RATE * 0.01);
        field_centric_rotation_lock_request_ =
                new ChassisRequest.FieldCentricFacingAngle()
                        .withDriveRequestType(DriveControlMode.OPEN_LOOP)
                        .withSteerRequestType(SteerControlMode.CLOSED_LOOP)
                        .withDeadband(CONSTANTS.MAX_TRANSLATION_RATE * 0.01)
                        .withRotationalDeadband(CONSTANTS.MAX_ANGULAR_RATE * 0.01)
                        .withHeadingController(heading_controller_)
                        .withXPositiveReference(XPositiveReference.OperatorPerspective);
        choreo_rotation_lock_request_ =
                new ChassisRequest.FieldCentricFacingAngle()
                        .withDriveRequestType(DriveControlMode.CLOSED_LOOP)
                        .withSteerRequestType(SteerControlMode.CLOSED_LOOP)
                        .withDeadband(CONSTANTS.MAX_TRANSLATION_RATE * 0.01)
                        .withRotationalDeadband(CONSTANTS.MAX_ANGULAR_RATE * 0.01)
                        .withHeadingController(heading_controller_)
                        .withXPositiveReference(XPositiveReference.TowardsRedAlliance);
        // Its speeds are field coordinates, not driver inputs, so it must not follow the operator
        // perspective. A request of its own also keeps its turn limit out of rotation lock.
        tractor_beam_request_ =
                new ChassisRequest.FieldCentricFacingAngle()
                        .withDriveRequestType(DriveControlMode.OPEN_LOOP)
                        .withSteerRequestType(SteerControlMode.CLOSED_LOOP)
                        .withDeadband(CONSTANTS.MAX_TRANSLATION_RATE * 0.01)
                        .withRotationalDeadband(CONSTANTS.MAX_ANGULAR_RATE * 0.01)
                        .withHeadingController(heading_controller_)
                        .withXPositiveReference(XPositiveReference.TowardsRedAlliance);
        robot_centric_rotation_lock_request_ =
                new ChassisRequest.RobotCentricFacingAngle()
                        .withDriveRequestType(DriveControlMode.CLOSED_LOOP)
                        .withSteerRequestType(SteerControlMode.CLOSED_LOOP)
                        .withDeadband(CONSTANTS.MAX_TRANSLATION_RATE * 0.01)
                        .withRotationalDeadband(CONSTANTS.MAX_ANGULAR_RATE * 0.01)
                        .withHeadingController(heading_controller_);
        field_speeds_request_ =
                new ChassisRequest.ApplyFieldSpeeds()
                        .withDriveRequestType(DriveControlMode.CLOSED_LOOP)
                        .withSteerRequestType(SteerControlMode.CLOSED_LOOP);
        chassis_speeds_request_ =
                new ChassisRequest.ApplyChassisSpeeds()
                        .withDriveRequestType(DriveControlMode.CLOSED_LOOP)
                        .withSteerRequestType(SteerControlMode.CLOSED_LOOP);
        brake_request_ = new ChassisRequest.SwerveDriveBrake();

        TunablePid.create(getSubsystemKey() + "TractorBeam/Gains", tractor_beam_controller_);
        TunablePid.create(
                getSubsystemKey() + "Choreo/Translation/Gains",
                choreo_x_controller_,
                choreo_y_controller_);
        TunablePid.create(
                getSubsystemKey() + "Choreo/Rotation/Gains", choreo_theta_controller_);
        TunablePid.create(
                getSubsystemKey() + "RotationLock/Gains",
                field_centric_rotation_lock_request_.HeadingController);
        MwLog.tunable(
                getSubsystemKey() + "Driver/VelocityScalar",
                tele_op_velocity_scalar_,
                this::setTeleOpVelocityScalar);
        MwLog.tunable(
                getSubsystemKey() + "Driver/VelocityRateLimitScalar",
                tele_op_velocity_rl_scalar_,
                this::setTeleOpVelocityRateLimitScalar);
    }

    @Override
    public void reset() {
        system_state_ = SwerveStates.IDLE;
    }

    @Override
    public List<SubsystemIoBase> getIos() {
        return Arrays.asList(swerve_mech_);
    }

    /**
     * Rewrites the wanted state before the transition is handled, every loop. By default, holding
     * the driver POV forces the matching crawl state (see {@link #crawlVariantOf(SwerveStates)});
     * otherwise {@code wanted} is returned unchanged. Override to change that policy.
     *
     * @param wanted the state requested through {@link #setWantedState}
     * @return the state to actually transition to
     */
    protected SwerveStates remapWantedState(SwerveStates wanted) {
        if (driver_inputs_.pov().get().isPresent()) {
            return crawlVariantOf(wanted);
        }
        return wanted;
    }

    /**
     * Maps a state to the crawl state that preserves its frame and rotation lock: field-centric
     * states map to field-centric crawl, rotation-locked states to rotation-locked crawl, and
     * everything else to robot-centric crawl.
     *
     * @param state the state to map
     * @return the matching crawl state
     */
    protected static SwerveStates crawlVariantOf(SwerveStates state) {
        return switch (state) {
            case FIELD_CENTRIC_ROTATION_LOCK, CRAWL_FIELD_CENTRIC_ROTATION_LOCK ->
                    SwerveStates.CRAWL_FIELD_CENTRIC_ROTATION_LOCK;
            case ROBOT_CENTRIC_ROTATION_LOCK,
                            CHASSIS_SPEEDS_ROTATION_LOCK,
                            CRAWL_ROBOT_CENTRIC_ROTATION_LOCK ->
                    SwerveStates.CRAWL_ROBOT_CENTRIC_ROTATION_LOCK;
            case FIELD_CENTRIC, CRAWL_FIELD_CENTRIC -> SwerveStates.CRAWL_FIELD_CENTRIC;
            default -> SwerveStates.CRAWL_ROBOT_CENTRIC;
        };
    }

    @Override
    protected void handleStateTransition(SwerveStates wanted_state) {
        wanted_state = remapWantedState(wanted_state);

        boolean in_choreo = isChoreoState(system_state_);
        boolean to_choreo = isChoreoState(wanted_state);

        if (in_choreo && !to_choreo) {
            // Leaving Choreo following
            choreo_timer_.stop();
            choreo_event_tracker_.stop();
        } else if (!in_choreo && to_choreo) {
            // Entering Choreo following; switching between the two Choreo states keeps the timer
            choreo_x_controller_.reset();
            choreo_y_controller_.reset();
            choreo_theta_controller_.reset();
            choreo_timer_.restart();
            choreo_event_tracker_.start();
        }
        if (wanted_state == SwerveStates.CHOREO_PATH_ROTATION_LOCK) {
            choreo_sample_to_apply_ = desired_choreo_traj_.sampleAt(choreo_timer_.get(), false);
        }

        system_state_ = wanted_state;
    }

    private static boolean isChoreoState(SwerveStates state) {
        return state == SwerveStates.CHOREO_PATH || state == SwerveStates.CHOREO_PATH_ROTATION_LOCK;
    }

    @Override
    public void updateLogic(double timestamp) {
        ChassisVelocities controller_inputs = calculateSpeedsBasedOnJoystickInputs();
        // Update the request to apply based on the system state
        switch (system_state_) {
            case ROBOT_CENTRIC:
                swerve_mech_.setChassisRequest(
                        robot_centric_request_.withSpeeds(controller_inputs));
                desired_chassis_speeds_ = controller_inputs;
                break;
            case FIELD_CENTRIC:
                swerve_mech_.setChassisRequest(
                        field_centric_request_.withSpeeds(controller_inputs));
                desired_chassis_speeds_ = removeOperatorPerspective(controller_inputs);
                break;
            case CHOREO_PATH:
                choreoPathState();
                break;
            case TRACTOR_BEAM:
                tractorBeamState();
                break;
            case CHASSIS_SPEEDS:
                swerve_mech_.setChassisRequest(
                        chassis_speeds_request_.withSpeeds(desired_chassis_speeds_));
                break;
            case CRAWL_ROBOT_CENTRIC:
                handleCrawlState(false);
                break;
            case CRAWL_FIELD_CENTRIC:
                handleFieldCentricCrawlState(false);
                break;
            case ROBOT_CENTRIC_ROTATION_LOCK:
                swerve_mech_.setChassisRequest(
                        robot_centric_rotation_lock_request_
                                .withTargetHeading(desired_rotation_lock_rot_)
                                .withSpeeds(controller_inputs)
                                .withCenterOfRotation(desired_rotation_lock_cor_)
                                .withHeadingFeedforward(desired_rotation_lock_feedforward_));
                desired_chassis_speeds_ = controller_inputs;
                logRotationLock();
                break;
            case FIELD_CENTRIC_ROTATION_LOCK:
                swerve_mech_.setChassisRequest(
                        field_centric_rotation_lock_request_
                                .withTargetHeading(desired_rotation_lock_rot_)
                                .withSpeeds(controller_inputs)
                                .withCenterOfRotation(desired_rotation_lock_cor_)
                                .withHeadingFeedforward(desired_rotation_lock_feedforward_));
                logRotationLock();
                desired_chassis_speeds_ = removeOperatorPerspective(controller_inputs);
                break;
            case CHOREO_PATH_ROTATION_LOCK:
                choreoPathRotationLockState();
                break;
            case CRAWL_ROBOT_CENTRIC_ROTATION_LOCK:
                handleCrawlState(true);
                break;
            case CRAWL_FIELD_CENTRIC_ROTATION_LOCK:
                handleFieldCentricCrawlState(true);
                break;
            case CHASSIS_SPEEDS_ROTATION_LOCK:
                swerve_mech_.setChassisRequest(
                        robot_centric_rotation_lock_request_
                                .withTargetHeading(desired_rotation_lock_rot_)
                                .withSpeeds(desired_chassis_speeds_)
                                .withCenterOfRotation(desired_rotation_lock_cor_)
                                .withHeadingFeedforward(desired_rotation_lock_feedforward_));
                MwLog.log(getSubsystemKey() + "RotationLock/ChassisSpeed", desired_chassis_speeds_);
                logRotationLock();
                break;
            case TUNING:
                swerve_mech_.setChassisRequest(
                        chassis_speeds_request_.withSpeeds(desired_chassis_speeds_));
                break;
            case BRAKE:
                swerve_mech_.setChassisRequest(brake_request_);
                desired_chassis_speeds_ = removeOperatorPerspective(controller_inputs);
                break;
            case IDLE:
            default:
                desired_chassis_speeds_ = new ChassisVelocities();
                swerve_mech_.setChassisRequest(
                        new ChassisRequest.ApplyChassisSpeeds().withSpeeds(new ChassisVelocities()));
                break;
        }
        // Set state static request parameters
        swerve_mech_.setChassisRequestParameters(getFieldPose(), operator_forward_direction_);
        MwLog.log(getSubsystemKey() + "Chassis/Desired", desired_chassis_speeds_);
    }

    private void logRotationLock() {
        MwLog.log(
                getSubsystemKey() + "RotationLock/Rotation",
                desired_rotation_lock_rot_.getRadians(),
                Radians);
        MwLog.log(getSubsystemKey() + "RotationLock/CenterOfRotation", desired_rotation_lock_cor_);
    }

    // ------------------------------------------------
    // State Handlers
    // ------------------------------------------------

    /**
     * Handles the TRACTOR_BEAM state by calculating the necessary chassis speeds to move towards
     * the desired tractor beam pose.
     */
    private void tractorBeamState() {
        Translation2d translation_to_desired_point =
                desired_tractor_beam_pose_.getTranslation().minus(getFieldPose().getTranslation());
        double linear_distance = translation_to_desired_point.getNorm();
        double friction_constant = 0.0;
        if (linear_distance >= UnitConversions.inchesToMeters(0.5)) {
            friction_constant =
                    CONSTANTS.TRACTOR_BEAM_STATIC_FRICTION_CONSTANT
                            * CONSTANTS.MAX_TRANSLATION_RATE;
        }
        Rotation2d direction_of_travel = translation_to_desired_point.getAngle().orElse(Rotation2d.ZERO);
        double velocity_output =
                Math.min(
                        Math.abs(tractor_beam_controller_.calculate(linear_distance, 0))
                                + friction_constant,
                        max_lin_vel_for_tractor_beam_);
        double x_component = velocity_output * direction_of_travel.getCos();
        double y_component = velocity_output * direction_of_travel.getSin();

        MwLog.log(
                getSubsystemKey() + "TractorBeam/XVelocityComponent", x_component, MetersPerSecond);
        MwLog.log(
                getSubsystemKey() + "TractorBeam/YVelocityComponent", y_component, MetersPerSecond);
        MwLog.log(
                getSubsystemKey() + "TractorBeam/VelocityOutput", velocity_output, MetersPerSecond);
        MwLog.log(getSubsystemKey() + "TractorBeam/LinearDistance", linear_distance, Meters);
        MwLog.log(
                getSubsystemKey() + "TractorBeam/DirectionOfTravel",
                direction_of_travel.getRadians(),
                Radians);
        MwLog.log(getSubsystemKey() + "TractorBeam/DesiredPose", desired_tractor_beam_pose_);

        desired_chassis_speeds_ = new ChassisVelocities(x_component, y_component, 0.0);
        swerve_mech_.setChassisRequest(
                tractor_beam_request_
                        .withSpeeds(desired_chassis_speeds_)
                        .withTargetHeading(desired_tractor_beam_pose_.getRotation())
                        .withMaxAbsRotationalRate(max_ang_vel_for_tractor_beam_));
    }

    private Pose2d choreoPathCommon() {
        Pose2d pose = getFieldPose();

        choreo_sample_to_apply_ = desired_choreo_traj_.sampleAt(choreo_timer_.get(), false);

        choreo_event_tracker_.update(choreo_timer_.get());
        if (choreo_sample_to_apply_.isPresent()) {
            SwerveSample sample = choreo_sample_to_apply_.get();
            MwLog.log(getSubsystemKey() + "Choreo/TimerValue", choreo_timer_.get(), Seconds);
            MwLog.log(getSubsystemKey() + "Choreo/TrajName", desired_choreo_traj_.name());
            MwLog.log(
                    getSubsystemKey() + "Choreo/TotalTime",
                    desired_choreo_traj_.getTotalTime(),
                    Seconds);
            // Pause the timer while the robot lags the sample by more than the look-ahead distance
            if (sample.getPose().getTranslation().getDistance(pose.getTranslation())
                    > CONSTANTS.CHOREO_LOOK_AHEAD) {
                choreo_timer_.stop();
            } else {
                choreo_timer_.start();
            }
        }
        return pose;
    }

    /**
     * Handles the CHOREO_PATH state by applying the appropriate chassis speeds based on the current
     * trajectory sample and PID controller outputs.
     */
    private void choreoPathState() {
        Pose2d pose = choreoPathCommon();

        if (choreo_sample_to_apply_.isPresent()) {
            SwerveSample sample = choreo_sample_to_apply_.get();
            MwLog.log(getSubsystemKey() + "Choreo/Sample/Pose", sample.getPose());
            MwLog.log(
                    getSubsystemKey() + "Choreo/Sample/Velocities",
                    sample.getChassisSpeeds());

            ChassisVelocities target_speeds = sample.getChassisSpeeds();
            target_speeds.vx +=
                    choreo_x_controller_.calculate(pose.getX(), sample.x);
            target_speeds.vy +=
                    choreo_y_controller_.calculate(pose.getY(), sample.y);
            target_speeds.omega +=
                    choreo_theta_controller_.calculate(
                            pose.getRotation().getRadians(), sample.heading);

            desired_chassis_speeds_ = target_speeds;
            swerve_mech_.setChassisRequest(
                    field_speeds_request_.withSpeeds(desired_chassis_speeds_));
        } else {
            // If no sample is available, we will just stop the robot
            desired_chassis_speeds_ = new ChassisVelocities();
            swerve_mech_.setChassisRequest(new ChassisRequest.Idle());
        }
    }

    /**
     * Handles the CHOREO_PATH_ROTATION_LOCK state by applying chassis speeds based on the current
     * trajectory sample, but overriding the rotation to a fixed desired rotation.
     */
    private void choreoPathRotationLockState() {
        Pose2d pose = choreoPathCommon();

        if (choreo_sample_to_apply_.isPresent()) {
            SwerveSample sample = choreo_sample_to_apply_.get();
            // Generate new pose with overridden rotation
            Pose2d overridden_pose =
                    new Pose2d(sample.getPose().getTranslation(), desired_rotation_lock_rot_);
            MwLog.log(getSubsystemKey() + "Choreo/Sample/Pose", overridden_pose);
            // Generate new chassis speeds with overridden rotation speed
            ChassisVelocities overridden_speeds = sample.getChassisSpeeds();
            overridden_speeds.omega = 0.0;
            MwLog.log(getSubsystemKey() + "Choreo/Sample/Velocities", overridden_speeds);

            ChassisVelocities target_speeds = overridden_speeds;
            target_speeds.vx +=
                    choreo_x_controller_.calculate(pose.getX(), sample.x);
            target_speeds.vy +=
                    choreo_y_controller_.calculate(pose.getY(), sample.y);

            desired_chassis_speeds_ = target_speeds;
            swerve_mech_.setChassisRequest(
                    choreo_rotation_lock_request_
                            .withSpeeds(desired_chassis_speeds_)
                            .withTargetHeading(desired_rotation_lock_rot_));
        } else {
            // If no sample is available, we will just stop the robot
            desired_chassis_speeds_ = new ChassisVelocities();
            swerve_mech_.setChassisRequest(new ChassisRequest.Idle());
        }
    }

    /**
     * Handles crawl states (robot-centric POV movement at reduced speed).
     *
     * @param is_rotation_locked whether the rotation should be locked to a target heading
     */
    private void handleCrawlState(boolean is_rotation_locked) {
        desired_chassis_speeds_ = calculateSpeedBasedOnPOVInputs();
        if (is_rotation_locked) {
            swerve_mech_.setChassisRequest(
                    robot_centric_rotation_lock_request_
                            .withTargetHeading(desired_rotation_lock_rot_)
                            .withSpeeds(desired_chassis_speeds_)
                            .withCenterOfRotation(desired_rotation_lock_cor_)
                            .withHeadingFeedforward(desired_rotation_lock_feedforward_));
            logRotationLock();
        } else {
            swerve_mech_.setChassisRequest(
                    robot_centric_request_.withSpeeds(desired_chassis_speeds_));
        }
    }

    /**
     * Handles field-centric crawl states (POV movement at reduced speed relative to field).
     *
     * @param is_rotation_locked whether the rotation should be locked to a target heading
     */
    private void handleFieldCentricCrawlState(boolean is_rotation_locked) {
        desired_chassis_speeds_ = calculateSpeedBasedOnPOVInputs();
        if (is_rotation_locked) {
            swerve_mech_.setChassisRequest(
                    field_centric_rotation_lock_request_
                            .withTargetHeading(desired_rotation_lock_rot_)
                            .withSpeeds(desired_chassis_speeds_)
                            .withCenterOfRotation(desired_rotation_lock_cor_)
                            .withHeadingFeedforward(desired_rotation_lock_feedforward_));
            logRotationLock();
        } else {
            swerve_mech_.setChassisRequest(
                    field_centric_request_.withSpeeds(desired_chassis_speeds_));
        }
    }

    // ------------------------------------------------
    // Chassis Control Methods
    // ------------------------------------------------

    /**
     * Updates the internal target for the robot to follow in CHOREO_PATH or
     * CHOREO_PATH_ROTATION_LOCK
     *
     * @param trajectory the trajectory for the robot to follow
     */
    public void setDesiredChoreoTrajectory(ChoreoTrajectory trajectory) {
        desired_choreo_traj_ = trajectory.getTrajectory();

        // Load events from the trajectory (passes trajectory so poses can be extracted)
        choreo_event_tracker_.setEvents(trajectory);

        // Reset the timer if we are already in a choreo path state to restart the new
        // trajectory
        if (system_state_ == SwerveStates.CHOREO_PATH
                || system_state_ == SwerveStates.CHOREO_PATH_ROTATION_LOCK) {
            choreo_timer_.reset();
            choreo_event_tracker_.start();
            choreo_x_controller_.reset();
            choreo_y_controller_.reset();
            choreo_theta_controller_.reset();
        }

        // Log the trajectory poses for debugging
        MwLog.log(getSubsystemKey() + "Choreo/Trajectory", desired_choreo_traj_.getPoses());
    }

    /**
     * Command version of {@link #setDesiredChoreoTrajectory(ChoreoTrajectory)}
     *
     * @param trajectory the trajectory for the robot to follow
     * @return A command that sets the desired choreo trajectory
     */
    public Command setDesiredChoreoTrajectoryCommand(Supplier<ChoreoTrajectory> trajectory) {
        return Commands.runOnce(() -> setDesiredChoreoTrajectory(trajectory.get()));
    }

    /**
     * Updates the internal target for the robot to reach in TRACTOR_BEAM
     *
     * @param pose target pose for the robot to reach
     */
    public void setDesiredTractorBeamPose(Pose2d pose) {
        desired_tractor_beam_pose_ = pose;
        max_lin_vel_for_tractor_beam_ = CONSTANTS.MAX_TRANSLATION_RATE;
        max_ang_vel_for_tractor_beam_ = 0.0;
    }

    /**
     * Updates the internal target for the robot to reach in TRACTOR_BEAM
     *
     * @param pose target pose for the robot to reach
     * @param max_lin_vel maximum linear velocity for the robot to reach the target pose
     */
    public void setDesiredTractorBeamPoseWithMaxLinVel(Pose2d pose, double max_lin_vel) {
        max_lin_vel_for_tractor_beam_ = max_lin_vel;
        max_ang_vel_for_tractor_beam_ = 0.0;
        desired_tractor_beam_pose_ = pose;
    }

    /**
     * Updates the internal target for the robot to reach in TRACTOR_BEAM
     *
     * @param pose target pose for the robot to reach
     * @param max_ang_vel maximum angular velocity for the robot to reach the target pose
     */
    public void setDesiredTractorBeamPoseWithMaxAngVel(Pose2d pose, double max_ang_vel) {
        max_lin_vel_for_tractor_beam_ = CONSTANTS.MAX_TRANSLATION_RATE;
        max_ang_vel_for_tractor_beam_ = max_ang_vel;
        desired_tractor_beam_pose_ = pose;
    }

    /**
     * Updates the internal target for the robot to reach in TRACTOR_BEAM
     *
     * @param pose target pose for the robot to reach
     * @param max_lin_vel maximum linear velocity for the robot to reach the target pose
     * @param max_ang_vel maximum angular velocity for the robot to reach the target pose
     */
    public void setTractorBeamPoseWithConstraints(
            Pose2d pose, double max_lin_vel, double max_ang_vel) {
        max_lin_vel_for_tractor_beam_ = max_lin_vel;
        max_ang_vel_for_tractor_beam_ = max_ang_vel;
        desired_tractor_beam_pose_ = pose;
    }

    /**
     * Updates the robot-relative speeds driven in CHASSIS_SPEEDS, CHASSIS_SPEEDS_ROTATION_LOCK and
     * TUNING.
     *
     * @param speeds desired chassis speeds
     */
    public void setDesiredChassisSpeed(ChassisVelocities speeds) {
        desired_chassis_speeds_ = speeds;
    }

    /**
     * Updates the heading to hold in the rotation-lock states, turning around the robot center.
     *
     * @param rotation desired rotation to lock to
     */
    public void setDesiredRotationLock(Rotation2d rotation) {
        setDesiredRotationLockCOR(rotation, Translation2d.ZERO);
    }

    /**
     * Updates the heading to hold in the rotation-lock states, turning around a center point.
     *
     * @param rotation desired rotation to lock to
     * @param center_point desired center point to rotate around
     */
    public void setDesiredRotationLockCOR(Rotation2d rotation, Translation2d center_point) {
        desired_rotation_lock_rot_ = rotation;
        desired_rotation_lock_cor_ = center_point;
        desired_rotation_lock_feedforward_ = 0.0;
    }

    /**
     * Updates the heading to hold in the rotation-lock states, with a rotational feedforward,
     * turning around a center point.
     *
     * @param rotation desired rotation to lock to
     * @param center_point desired center point to rotate around
     * @param feedforward feedforward rotational velocity in rad/s
     */
    public void setDesiredRotationLockCORWithFF(
            Rotation2d rotation, Translation2d center_point, double feedforward) {
        desired_rotation_lock_rot_ = rotation;
        desired_rotation_lock_cor_ = center_point;
        desired_rotation_lock_feedforward_ = feedforward;
    }

    /**
     * Command version of {@link #setDesiredChassisSpeed(ChassisVelocities)} that sets the desired
     * chassis speeds for tuning purposes.
     *
     * @param speeds desired chassis speeds (robot relative)
     * @return a command that sets the desired chassis speeds
     */
    public Command chassisTuningCommand(ChassisVelocities speeds) {
        return Commands.startEnd(
                        () -> {
                            setDesiredChassisSpeed(speeds);
                            setWantedState(SwerveStates.TUNING);
                        },
                        () -> {
                            setWantedState(SwerveStates.FIELD_CENTRIC);
                        })
                .withName(
                        "Chassis Tuning : X="
                                + speeds.vx
                                + " Y="
                                + speeds.vy
                                + " Omega="
                                + speeds.omega);
    }

    /**
     * Toggles between FIELD_CENTRIC and ROBOT_CENTRIC modes.
     *
     * @return A command that toggles the field centric mode
     */
    public Command toggleFieldCentric() {
        String new_mode =
                (system_state_ == SwerveStates.FIELD_CENTRIC) ? "ROBOT_CENTRIC" : "FIELD_CENTRIC";
        return Commands.runOnce(
                        () -> {
                            if (system_state_ == SwerveStates.FIELD_CENTRIC) {
                                setWantedState(SwerveStates.ROBOT_CENTRIC);
                            } else {
                                setWantedState(SwerveStates.FIELD_CENTRIC);
                            }
                        })
                .withName("Toggle Field Centric: " + new_mode);
    }

    // ------------------------------------------------
    // Operator Interface Methods
    // ------------------------------------------------

    /**
     * Calculates chassis speeds based on joystick inputs.
     *
     * @return the controller inputs as a ChassisVelocities object, where the x and y components
     *     represent the translation speeds and the omega component represents the angular speed
     */
    private ChassisVelocities calculateSpeedsBasedOnJoystickInputs() {
        if (MatchState.getAlliance().isEmpty()) {
            return new ChassisVelocities();
        }

        double x_magnitude =
                -MathUtil.applyDeadband(
                        driver_inputs_.left_y().getAsDouble(), CONSTANTS.CONTROLLER_DEADBAND);
        double y_magnitude =
                -MathUtil.applyDeadband(
                        driver_inputs_.left_x().getAsDouble(), CONSTANTS.CONTROLLER_DEADBAND);
        double angular_magnitude =
                -MathUtil.applyDeadband(
                        driver_inputs_.right_x().getAsDouble(), CONSTANTS.CONTROLLER_DEADBAND);
        MwLog.log(
                getSubsystemKey() + "Driver/JoystickRaw",
                new ChassisVelocities(x_magnitude, y_magnitude, angular_magnitude));

        // Calculate base inputs as velocities (apply scalar)
        x_magnitude = x_magnitude * CONSTANTS.MAX_TRANSLATION_RATE * tele_op_velocity_scalar_;
        y_magnitude = y_magnitude * CONSTANTS.MAX_TRANSLATION_RATE * tele_op_velocity_scalar_;
        angular_magnitude = angular_magnitude * CONSTANTS.MAX_ANGULAR_RATE;

        // Apply slew rate limiters to smooth inputs
        x_magnitude = x_tele_op_velocity_slew_limiter_.calculate(x_magnitude);
        y_magnitude = y_tele_op_velocity_slew_limiter_.calculate(y_magnitude);

        ChassisVelocities speeds = new ChassisVelocities(x_magnitude, y_magnitude, angular_magnitude);
        MwLog.log(getSubsystemKey() + "Driver/JoystickFiltered", speeds);
        return speeds;
    }

    /**
     * Calculates chassis speeds based on POV inputs. The POV angle is used to determine the
     * direction
     *
     * @return the controller inputs as a ChassisVelocities object, where the x and y components
     *     represent the translation speeds and the omega component represents the angular speed
     */
    private ChassisVelocities calculateSpeedBasedOnPOVInputs() {
        Optional<Rotation2d> pov = driver_inputs_.pov().get();
        if (pov.isEmpty()) {
            return new ChassisVelocities();
        }

        // Calculate the x and y magnitudes based on the POV angle
        double x_magnitude = pov.get().getCos();
        double y_magnitude = -pov.get().getSin(); // Negate because WPILib Y+ is left
        double angular_magnitude =
                -MathUtil.applyDeadband(
                        driver_inputs_.right_x().getAsDouble(), CONSTANTS.CONTROLLER_DEADBAND);

        ChassisVelocities speeds =
                new ChassisVelocities(
                        x_magnitude * CONSTANTS.MAX_CRAWL_RATE,
                        y_magnitude * CONSTANTS.MAX_CRAWL_RATE,
                        angular_magnitude * CONSTANTS.MAX_ANGULAR_RATE);
        MwLog.log(getSubsystemKey() + "Driver/PovRequest", speeds);
        return speeds;
    }

    /**
     * Sets the operator forward direction based on the operator's perspective.
     *
     * @param reference the operator's perspective reference
     */
    public void setOperatorForwardDirection(OperatorPerspective reference) {
        setOperatorForwardDirection(reference.heading);
    }

    /**
     * Sets which field heading is "forward" for the driver.
     *
     * @param heading the heading, usually from {@link OperatorPerspective#forward}
     */
    public void setOperatorForwardDirection(Rotation2d heading) {
        operator_forward_direction_ = heading;
        MwLog.log(
                getSubsystemKey() + "Driver/Forward",
                operator_forward_direction_.getDegrees(),
                Degrees);
    }

    /**
     * Sets the teleop velocity scalar to scale the robot's speed.
     *
     * @param scalar the scalar value to set, clamped between 0 and 1
     */
    public void setTeleOpVelocityScalar(double scalar) {
        tele_op_velocity_scalar_ = Math.clamp(scalar, 0, 1);
    }

    /**
     * Sets the teleop velocity rate limit scalar. This updates the slew rate limiters dynamically
     * to control acceleration/deceleration smoothness.
     *
     * @param rate_limit_scalar the scalar to apply to the max translation rate for slew limiting
     */
    public void setTeleOpVelocityRateLimitScalar(double rate_limit_scalar) {
        tele_op_velocity_rl_scalar_ = Math.clamp(rate_limit_scalar, 0.0, 1.0);
        // Update the rate limits dynamically without losing state
        x_tele_op_velocity_slew_limiter_.setRateLimit(
                CONSTANTS.MAX_TRANSLATION_ACCEL * tele_op_velocity_rl_scalar_);
        y_tele_op_velocity_slew_limiter_.setRateLimit(
                CONSTANTS.MAX_TRANSLATION_ACCEL * tele_op_velocity_rl_scalar_);
    }

    // ------------------------------------------------
    // Status Check Methods
    // ------------------------------------------------

    /**
     * Checks if the robot is at the tractor beam setpoint.
     *
     * @return true if the robot is at the tractor beam setpoint, false otherwise
     */
    public boolean isAtTractorBeamSetpoint() {
        return MathUtil.isNear(
                0.0,
                getDistanceFromTractorBeamSetpoint(),
                CONSTANTS.TRACTOR_BEAM_TRANSLATION_ERROR_MARGIN);
    }

    /**
     * Checks if the robot is at the desired rotation.
     *
     * @return true if the robot is at the desired rotation, false otherwise
     */
    public boolean isAtDesiredRotation() {
        return isAtDesiredRotation(UnitConversions.degreesToRadians(10.0));
    }

    /**
     * Checks if the robot is at the desired rotation within a specified tolerance.
     *
     * @param tolerance the tolerance in radians
     * @return true if the robot is at the desired rotation within the tolerance, false otherwise
     */
    public boolean isAtDesiredRotation(double tolerance) {
        return Math.abs(field_centric_rotation_lock_request_.HeadingController.getError())
                < tolerance;
    }

    /**
     * True while following a Choreo path with its timer paused. The timer stops whenever the robot
     * lags the current sample by more than {@code CHOREO_LOOK_AHEAD} (pushed, blocked, bumped) and
     * restarts once it catches up, so a long pause means the robot is stuck.
     *
     * @return true in a Choreo state with the path timer stopped
     */
    public boolean isChoreoTimerPaused() {
        return isChoreoState(system_state_) && !choreo_timer_.isRunning();
    }

    /**
     * Checks if the choreo trajectory time has elapsed.
     *
     * @return true if the choreo trajectory time has elapsed, false otherwise
     */
    public boolean hasChoreoTimeElapsed() {
        if (!isChoreoState(system_state_)) {
            return false;
        }
        return choreo_timer_.get() >= desired_choreo_traj_.getTotalTime();
    }

    /**
     * Checks if the choreo trajectory time has elapsed for a specified total time.
     *
     * @param total_time the total time to check against
     * @return true if the choreo trajectory time has elapsed, false otherwise
     */
    public boolean hasChoreoTimeElapsed(double total_time) {
        if (!isChoreoState(system_state_)) {
            return false;
        }
        return choreo_timer_.get() >= total_time;
    }

    /**
     * Checks if the robot is at the choreo setpoint.
     *
     * @return true if the robot is at the choreo setpoint, false otherwise
     */
    public boolean isAtChoreoSetpoint() {
        if (!isChoreoState(system_state_)) {
            return false;
        }
        Pose2d pose = getFieldPose();
        Pose2d final_pose = desired_choreo_traj_.getFinalPose(false).get();
        SwerveSample final_sample = desired_choreo_traj_.getFinalSample(false).get();
        ChassisVelocities field_speeds = getCurrentChassisSpeedsFieldRelative();
        return MathUtil.isNear(
                        final_pose.getX(), pose.getX(), CONSTANTS.CHOREO_TRANSLATION_ERROR_MARGIN)
                && MathUtil.isNear(
                        final_pose.getY(), pose.getY(), CONSTANTS.CHOREO_TRANSLATION_ERROR_MARGIN)
                && MathUtil.isNear(
                        final_sample.vx,
                        field_speeds.vx,
                        CONSTANTS.CHOREO_VELOCITY_ERROR_MARGIN)
                && MathUtil.isNear(
                        final_sample.vy,
                        field_speeds.vy,
                        CONSTANTS.CHOREO_VELOCITY_ERROR_MARGIN)
                && choreo_timer_.get() >= desired_choreo_traj_.getTotalTime();
    }

    /**
     * Checks if the robot is at the end of the choreo trajectory or at the tractor beam setpoint.
     *
     * @return true if the robot is at the end of the choreo trajectory or at the tractor beam
     *     setpoint, false otherwise
     */
    public boolean isAtEndOfChoreoTrajectoryOrTractorBeam() {
        if (desired_choreo_traj_ == null) {
            return isAtTractorBeamSetpoint();
        }
        Pose2d pose = getFieldPose();
        Pose2d final_pose = desired_choreo_traj_.getFinalPose(false).get();
        return (MathUtil.isNear(
                                final_pose.getX(),
                                pose.getX(),
                                CONSTANTS.CHOREO_TRANSLATION_ERROR_MARGIN)
                        && MathUtil.isNear(
                                final_pose.getY(),
                                pose.getY(),
                                CONSTANTS.CHOREO_TRANSLATION_ERROR_MARGIN))
                || isAtTractorBeamSetpoint();
    }

    /**
     * Gets the distance from the choreo endpoint.
     *
     * @return the distance from the choreo endpoint in meters
     */
    public double getDistanceFromChoreoEndpoint() {
        return desired_choreo_traj_
                .getFinalPose(false)
                .get()
                .minus(getFieldPose())
                .getTranslation()
                .getNorm();
    }

    /**
     * Gets the distance from the tractor beam setpoint.
     *
     * @return the distance from the tractor beam setpoint in meters
     */
    public double getDistanceFromTractorBeamSetpoint() {
        return desired_tractor_beam_pose_
                .getTranslation()
                .minus(getFieldPose().getTranslation())
                .getNorm();
    }

    // ------------------------------------------------
    // Choreo Event Methods
    // ------------------------------------------------

    /**
     * Gets a trigger for the specified Choreo event. The trigger will be true from when the event
     * timestamp is passed until trajectory ends. Use .onTrue() for one-time actions or .whileTrue()
     * for continuous actions.
     *
     * @param event_name The name of the event defined in Choreo
     * @return A Trigger that reads from the event HashMap
     */
    public Trigger getChoreoEventTimeTrigger(String event_name) {
        return choreo_event_tracker_.getTimeTrigger(event_name);
    }

    /**
     * Gets a trigger for the specified Choreo event that checks if the robot is at the event's
     * pose. This is a pose-only check (does not require time condition). The trigger will be true
     * when the robot is within tolerances of the event's pose.
     *
     * @param event_name The name of the event defined in Choreo
     * @param translation_tol The translation distance tolerance in meters
     * @param rotation_tol The rotation tolerance in radians
     * @return A Trigger that checks pose only
     */
    public Trigger getChoreoEventPoseTrigger(
            String event_name, double translation_tol, double rotation_tol) {
        return choreo_event_tracker_.getPoseTrigger(event_name, translation_tol, rotation_tol);
    }

    /**
     * Checks if a specific Choreo event has been passed during trajectory following.
     *
     * @param event_name The name of the event to check
     * @return true if the event has been passed, false otherwise
     */
    public boolean hasChoreoEventBeenPassed(String event_name) {
        return choreo_event_tracker_.hasEventBeenPassed(event_name);
    }

    /**
     * Gets the measured chassis translation velocity in meters per second by calculating the
     * magnitude of the current chassis speeds.
     *
     * @return the chassis translation velocity in meters per second
     */
    private double getChassisTranslationVelocity() {
        ChassisVelocities current_speeds = swerve_mech_.getCurrentChassisSpeeds();
        return Math.hypot(current_speeds.vx, current_speeds.vy);
    }

    /**
     * Gets the chassis angular velocity in radians per second from the current chassis speeds.
     *
     * @return the chassis angular velocity in radians per second
     */
    private double getChassisAngularVelocity() {
        return swerve_mech_.getCurrentChassisSpeeds().omega;
    }

    /**
     * Checks if the chassis is stationary by comparing the measured translation and angular
     * velocities to predefined thresholds.
     *
     * @return true if the chassis is stationary, false otherwise
     */
    public boolean isChassisStationary() {
        return getChassisTranslationVelocity() < CONSTANTS.STATIONARY_TRANSLATION_VELOCITY_THRESHOLD
                && Math.abs(getChassisAngularVelocity())
                        < CONSTANTS.STATIONARY_ANGULAR_VELOCITY_THRESHOLD;
    }

    // ------------------------------------------------
    // Chassis Property Methods
    // ------------------------------------------------

    /** Stores the current encoder readings as the module offsets. */
    public Command setModuleOffsets() {
        return Commands.runOnce(() -> swerve_mech_.setModuleOffsets())
                .withName("Set Module Offsets");
    }

    /** Zeros the gyro yaw to the operator forward direction. */
    public Command zeroGyroYaw() {
        return Commands.runOnce(() -> swerve_mech_.setGyroYaw(operator_forward_direction_))
                .withName(
                        "Zero Gyro Yaw: " + operator_forward_direction_.getDegrees() + " Degrees");
    }

    /**
     * Sets the gyro yaw to a specific heading. This is useful for setting the gyro to a known
     * heading during autonomous or if the gyro drifts significantly during a match.
     *
     * @param yaw the desired heading to set the gyro to
     */
    public void setGyroYaw(Rotation2d yaw) {
        swerve_mech_.setGyroYaw(yaw);
    }

    /**
     * Returns the current module states (turn angles and drive velocities) for all of the modules.
     */
    public SwerveModuleVelocity[] getCurrentModuleStates() {
        return swerve_mech_.getCurrentModuleStates();
    }

    /**
     * Returns the setpoint module states (turn angles and drive velocities) for all of the modules.
     */
    public SwerveModuleVelocity[] getSetpointModuleStates() {
        return swerve_mech_.getSetpointModuleStates();
    }

    /** Returns the module positions (turn angles and drive positions) for all of the modules. */
    public SwerveModulePosition[] getCurrentModulePositions() {
        return swerve_mech_.getModulePositions();
    }

    /** Returns the measured chassis speeds of the robot. */
    public ChassisVelocities getCurrentChassisSpeeds() {
        return swerve_mech_.getCurrentChassisSpeeds();
    }

    /** Returns the setpoint chassis speeds of the robot. */
    public ChassisVelocities getSetpointChassisSpeeds() {
        return swerve_mech_.getSetpointChassisSpeeds();
    }

    /** Returns the desired chassis speeds of the robot (target speeds from commands). */
    public ChassisVelocities getDesiredChassisSpeeds() {
        return desired_chassis_speeds_;
    }

    /** Returns the raw gyro rotation */
    public Rotation2d getGyroYaw() {
        return swerve_mech_.getGyroYaw();
    }

    /** Returns the raw gyro yaw rate */
    public double getGyroYawRate() {
        return swerve_mech_.getGyroYawRate();
    }

    /**
     * Returns the swerve drive kinematics instance.
     *
     * @return SwerveDriveKinematics object representing the swerve drive
     */
    public SwerveDriveKinematics getKinematics() {
        return swerve_mech_.getKinematics();
    }

    /** Returns the robot's field pose from the pose supplier given at construction. */
    public Pose2d getFieldPose() {
        return pose_supplier_.get();
    }

    /** Returns the measured chassis speeds rotated into the field frame. */
    public ChassisVelocities getCurrentChassisSpeedsFieldRelative() {
        return getCurrentChassisSpeeds().toFieldRelative(getFieldPose().getRotation());
    }

    /** Returns the underlying swerve mechanism for subclasses that need direct access. */
    protected SwerveMech getSwerveMech() {
        return swerve_mech_;
    }

    private ChassisVelocities removeOperatorPerspective(ChassisVelocities speeds) {
        Translation2d tmp = new Translation2d(speeds.vx, speeds.vy);
        tmp = tmp.rotateBy(operator_forward_direction_);
        return new ChassisVelocities(tmp.getX(), tmp.getY(), speeds.omega);
    }
}
