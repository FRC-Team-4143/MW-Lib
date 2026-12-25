package com.marswars.swerve_lib;

import org.wpilib.driverstation.RobotState;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.signals.NeutralModeValue;

import com.marswars.logging.MwLog;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.system.RobotController;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.Trigger;

import com.marswars.mechanisms.MechBase;
import com.marswars.sensors.gyro.Gyro;
import com.marswars.sensors.gyro.Pigeon2Gyro;
import com.marswars.swerve_lib.ChassisRequest.ChassisRequestParameters;
import com.marswars.swerve_lib.module.Module;
import com.marswars.swerve_lib.module.ModuleTalonFX;
import com.marswars.util.TunablePid;

/**
 * Mechanism implementation for a four-module swerve drivetrain.
 */
public class SwerveMech extends MechBase {

    private SwerveModuleVelocity[] current_module_states_ =
            new SwerveModuleVelocity[] {
                new SwerveModuleVelocity(),
                new SwerveModuleVelocity(),
                new SwerveModuleVelocity(),
                new SwerveModuleVelocity()
            };
    private SwerveModuleVelocity[] setpoint_module_states_ =
            new SwerveModuleVelocity[] {
                new SwerveModuleVelocity(),
                new SwerveModuleVelocity(),
                new SwerveModuleVelocity(),
                new SwerveModuleVelocity()
            };
    private SwerveModulePosition[] module_positions_ =
            new SwerveModulePosition[] {
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
            };
    private SwerveModulePosition[] module_deltas =
            new SwerveModulePosition[] {
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
            };
    private SwerveModulePosition[] last_module_positions_ =
            new SwerveModulePosition[] {
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition(),
                new SwerveModulePosition()
            };

    private ChassisVelocities current_chassis_speeds_ = new ChassisVelocities();
    private ChassisVelocities setpoint_chassis_speeds_ = new ChassisVelocities();
    private Rotation2d yaw_ = Rotation2d.ZERO;

    private ChassisRequest current_request_ = new ChassisRequest.Idle();
    private ChassisRequestParameters current_request_parameters_ = new ChassisRequestParameters();

    private final Module[] modules_ = new Module[4]; // FL, FR, BL, BR
    private final Gyro gyro_;

    private final SwerveDriveKinematics kinematics_;

    // Dedicated kinematics for skid detection. SwerveDriveKinematics caches module
    // headings internally, so reusing kinematics_ here would corrupt the drivetrain's
    // zero-velocity hold angles and snap the wheels into a rotation pattern.
    private final SwerveDriveKinematics skid_kinematics_;
    private double skid_range_;


    /**
     * Creates a new swerve mechanism using the provided drivetrain configuration.
     *
     * @param logging_prefix Logging prefix for telemetry
     * @param config Drivetrain configuration
     */
    public SwerveMech(
        String logging_prefix,
        SwerveDriveConfig config) {
        super(logging_prefix, "");

        // Configure the odom thread
        PhoenixOdometryThread.configure(
                config.FL_MODULE_CONSTANTS.drive_motor_config.canbus_name,
                config.FL_MODULE_CONSTANTS.wheel_radius_m,
                logging_prefix);

        modules_[0] =
                new ModuleTalonFX(
                        logging_prefix, 0, config.FL_MODULE_CONSTANTS);
        modules_[1] =
                new ModuleTalonFX(
                        logging_prefix, 1, config.FR_MODULE_CONSTANTS);
        modules_[2] =
                new ModuleTalonFX(
                        logging_prefix, 2, config.BL_MODULE_CONSTANTS);
        modules_[3] =
                new ModuleTalonFX(
                        logging_prefix, 3, config.BR_MODULE_CONSTANTS);

        gyro_ =
                new Pigeon2Gyro(
                        logging_prefix,
                        config.PIGEON2_ID,
                        config.PIGEON2_CANBUS_NAME);

        // configure the kinematics after the modules are created
        kinematics_ = new SwerveDriveKinematics(getModuleTranslations());
        // Independent kinematics for skid detection so its math never mutates the
        // drivetrain kinematics' cached module headings.
        skid_kinematics_ = new SwerveDriveKinematics(getModuleTranslations());
        skid_range_ = config.SKID_DETECTION_RANGE;

        // Requests scale all four wheels down together once one passes this speed, so the slowest
        // module sets it. Left at 0 every request would come out as "don't move".
        current_request_parameters_.maxWheelSpeed =
                Math.min(
                        Math.min(
                                config.FL_MODULE_CONSTANTS.speed_at_12_volts,
                                config.FR_MODULE_CONSTANTS.speed_at_12_volts),
                        Math.min(
                                config.BL_MODULE_CONSTANTS.speed_at_12_volts,
                                config.BR_MODULE_CONSTANTS.speed_at_12_volts));

        // Start odometry thread
        PhoenixOdometryThread.getInstance().start();

        SlotConfigs drive_position_gains =
                SlotConfigs.from(config.FL_MODULE_CONSTANTS.drive_motor_config.getAsFXConfig().Slot0);
        if (TunablePid.hasGains(drive_position_gains)) {
            TunablePid.create(
                    getLoggingKey() + "Drive/PositionGains",
                    this::setDrivePositionGains,
                    drive_position_gains);
        }
        TunablePid.create(
                getLoggingKey() + "Drive/VelocityGains",
                this::setDriveVelocityGains,
                SlotConfigs.from(config.FL_MODULE_CONSTANTS.drive_motor_config.getAsFXConfig().Slot1));
        TunablePid.create(
                getLoggingKey() + "Steer/PositionGains",
                this::setSteerGains,
                SlotConfigs.from(config.FL_MODULE_CONSTANTS.steer_motor_config.getAsFXConfig().Slot0));

        MwLog.tunable(
                getLoggingKey() + "Chassis/SkidRange",
                config.SKID_DETECTION_RANGE,
                (newRange) -> skid_range_ = newRange);

    }

    /**
     * The dashboard "SwerveDrive" widget: module angles and velocities plus the gyro angle. WPILib
     * 2027 has no Sendable, so this is logged through Telemetry every loop instead.
     */
    private final TelemetryLoggable swerve_widget_ =
            new TelemetryLoggable() {
                private static final String[] NAMES = {
                    "Front Left", "Front Right", "Back Left", "Back Right"
                };

                @Override
                public void logTo(TelemetryTable table) {
                    for (int i = 0; i < NAMES.length; i++) {
                        table.log(NAMES[i] + " Angle", modules_[i].getAngle().getRadians());
                        table.log(NAMES[i] + " Velocity", modules_[i].getVelocityMetersPerSec());
                    }
                    table.log("Robot Angle", getGyroYaw().getRadians());
                }

                @Override
                public String getTelemetryType() {
                    return "SwerveDrive";
                }
            };

    /** {@inheritDoc} */
    @Override
    public void readInputs(double timestamp) {
        for (var module : modules_) {
            module.readInputs(timestamp);
            module.logData();
        }
        gyro_.readInputs(timestamp);
        gyro_.logData();
        Telemetry.log("Swerve Drive", swerve_widget_);

        for (int i = 0; i < modules_.length; i++) {
            current_module_states_[i] = modules_[i].getCurrentState();
            setpoint_module_states_[i] = modules_[i].getSetpointState();
            module_positions_[i] = modules_[i].getPosition();
            module_deltas[i] =
                    new SwerveModulePosition(
                            module_positions_[i].distance
                                    - last_module_positions_[i].distance,
                            module_positions_[i].angle);
            last_module_positions_[i] = module_positions_[i];
        }
        current_chassis_speeds_ = kinematics_.toChassisVelocities(current_module_states_);
        setpoint_chassis_speeds_ = kinematics_.toChassisVelocities(setpoint_module_states_);

        // Update gyro angle
        if (gyro_.isConnected()) {
            // Use the real gyro angle
            yaw_ = gyro_.getYawPosition();
        } else {
            // Use the angle delta from the kinematics and module deltas
            Twist2d twist = kinematics_.toTwist2d(module_deltas);
            yaw_ = yaw_.plus(new Rotation2d(twist.dtheta));
            
            // Enqueue the calculated gyro rotation for odometry
            // This ensures pose estimation continues working even when gyro is disconnected
            if (!MwLog.isReplay()) {
                PhoenixOdometryThread.getInstance().enqueueGyroSamples(
                    new double[] {MwLog.timestampSeconds()},
                    new Rotation2d[] {yaw_});
            }
        }
    }

    /** {@inheritDoc} */
    public void writeOutputs(double timestamp) {
        // Stop moving when disabled
        if (RobotState.isDisabled()) {
            for (var module : modules_) {
                module.stop();
            }
        } else {
            current_request_parameters_.kinematics = kinematics_;
            current_request_parameters_.moduleLocations = getModuleTranslations();
            current_request_.apply(current_request_parameters_, modules_);

            // Modules do not have a write outputs method
            // for (Module module : modules_) {
            //     module.writeOutputs(timestamp);
            // }
        }
    }

    /** {@inheritDoc} */
    @Override
    public void logData() {
        MwLog.log(getLoggingKey() + "Modules/Measured", current_module_states_);
        MwLog.log(getLoggingKey() + "Modules/Setpoint", setpoint_module_states_);
        MwLog.log(getLoggingKey() + "Modules/Positions", module_positions_);
        MwLog.log(getLoggingKey() + "Chassis/Measured", current_chassis_speeds_);
        MwLog.log(getLoggingKey() + "Chassis/Setpoint", setpoint_chassis_speeds_);
        MwLog.log(getLoggingKey() + "Chassis/Yaw", yaw_);
        MwLog.log(getLoggingKey() + "Chassis/Rotation", getGyroRotation());
        MwLog.log(getLoggingKey() + "Chassis/IsSkidding", isSkidding());
        MwLog.log(
                getLoggingKey() + "Chassis/RequestType", current_request_.getClass().getSimpleName());
    }

    /**
     * Sets the chassis request for the swerve drive.
     *
     * @param request
     */
    public void setChassisRequest(ChassisRequest request) {
        current_request_ = request;
    }

    /**
     * Sets the chassis request parameters for the swerve drive.
     *
     * @param pose The current robot pose.
     * @param operator_forward_direction The operator's forward direction.
     */
    public void setChassisRequestParameters(Pose2d pose, Rotation2d operator_forward_direction) {
        current_request_parameters_.currentChassisSpeed = current_chassis_speeds_;
        current_request_parameters_.currentPose = pose;
        current_request_parameters_.updatePeriod =
                MwLog.timestampSeconds() - current_request_parameters_.timestamp;
        current_request_parameters_.timestamp = MwLog.timestampSeconds();
        current_request_parameters_.operatorForwardDirection = operator_forward_direction;
    }

    /**
     * Sets the gyro yaw position.
     *
     * @param yaw The desired yaw rotation.
     */
    public void setGyroYaw(Rotation2d yaw) {
        gyro_.setYaw(yaw);
    }

    /** Stores the current encoder readings as offsets */
    public void setModuleOffsets() {
        for (var module : modules_) {
            module.setModuleOffset();
        }
    }

    /**
     * Sets the neutral mode for all swerve modules.
     *
     * @param mode The desired neutral mode
     */
    public void setNeutralMode(NeutralModeValue mode) {
        for (var module : modules_) {
            module.setNeutralMode(mode);
        }
    }

    /**
     * Returns the array of swerve modules in order (FL, FR, BL, BR).
     *
     * @return the module array
     */
    public Module[] getModules() {
        return modules_;
    }

    /**
     * Returns the translations of the swerve drive modules.
     *
     * @return Translation2d[] array of module translations
     */
    private Translation2d[] getModuleTranslations() {
        return new Translation2d[] {
            modules_[0].getTranslation(), // FL
            modules_[1].getTranslation(), // FR
            modules_[2].getTranslation(), // BL
            modules_[3].getTranslation() // BR
        };
    }

    /**
     * Returns the measured chassis speeds of the robot.
     *
     * @return ChassisVelocities object representing the robot's chassis speeds
     */
    public ChassisVelocities getCurrentChassisSpeeds() {
        return current_chassis_speeds_;
    }

    /**
     * Returns the setpoint chassis speeds of the robot.
     *
     * @return ChassisVelocities object representing the robot's setpoint chassis speeds
     */
    public ChassisVelocities getSetpointChassisSpeeds() {
        return setpoint_chassis_speeds_;
    }

    /**
     * Returns the module states of the swerve drive.
     *
     * @return SwerveModuleVelocity[] array of module states
     */
    public SwerveModuleVelocity[] getCurrentModuleStates() {
        return current_module_states_;
    }

    /**
     * Detects wheel skid by comparing the per-module translational velocities after the
     * shared rotational component is removed. If the spread between the fastest and
     * slowest module exceeds the (speed-scaled) skid threshold, at least one wheel is
     * slipping relative to the others.
     *
     * @return true if the drivetrain is skidding, false otherwise
     */
    public boolean isSkidding() {
        SwerveModuleVelocity[] current = current_module_states_;
        SwerveModuleVelocity[] rotational =
                skid_kinematics_.toSwerveModuleVelocities(
                        new ChassisVelocities(0, 0, current_chassis_speeds_.omega));

        double min = Double.MAX_VALUE;
        double max = -Double.MAX_VALUE;
        for (int i = 0; i < current.length; i++) {
            Translation2d measured =
                    new Translation2d(current[i].velocity, current[i].angle);
            Translation2d rot =
                    new Translation2d(rotational[i].velocity, rotational[i].angle);
            double norm = measured.minus(rot).getNorm();
            min = Math.min(min, norm);
            max = Math.max(max, norm);
        }

        double range = max - min;
        double desired_norm =
                Math.hypot(
                        setpoint_chassis_speeds_.vx,
                        setpoint_chassis_speeds_.vy);
        double real_skid_range = desired_norm < 0.1 ? skid_range_ : skid_range_ * desired_norm;

        return range > real_skid_range;
    }

    /**
     * Returns the setpoint module states of the swerve drive.
     *
     * @return SwerveModuleVelocity[] array of setpoint module states
     */
    public SwerveModuleVelocity[] getSetpointModuleStates() {
        return setpoint_module_states_;
    }

    /**
     * Returns the module positions of the swerve drive.
     *
     * @return SwerveModulePosition[] array of module positions
     */
    public SwerveModulePosition[] getModulePositions() {
        return module_positions_;
    }

    /**
     * Returns the raw gyro rotation used for odometry.
     *
     * @return Rotation2d representing the raw gyro rotation
     */
    public Rotation2d getGyroYaw() {
        return yaw_;
    }

    /**
     * Returns the gyro yaw rate in radians per second.
     *
     * @return yaw rate in radians per second
     */
    public double getGyroYawRate(){
        return gyro_.getYawVelocityRadPerSec();
    }

    /**
     * Returns the gyro rotation as a Rotation3d containing pitch, yaw, and roll.
     *
     * @return Rotation3d representing the gyro rotation
     */
    public Rotation3d getGyroRotation() {
        return new Rotation3d(
            gyro_.getRollPosition().getRadians(),
            gyro_.getPitchPosition().getRadians(),
            gyro_.getYawPosition().getRadians());
    }

    /**
     * Returns the swerve drive kinematics instance
     *
     * @return SwerveDriveKinematics object representing the swerve drive
     */
    public SwerveDriveKinematics getKinematics() {
        return kinematics_;
    }

    /**
     * Sets the drive position gains for all modules.
     *
     * @param gains The SlotConfigs containing the position gains.
     */
    private void setDrivePositionGains(SlotConfigs gains) {
        setDriveGains(0, gains);
    }

    /**
     * Sets the drive velocity gains for all modules.
     *
     * @param gains The SlotConfigs containing the velocity gains.
     */
    private void setDriveVelocityGains(SlotConfigs gains) {
        setDriveGains(1, gains);
    }

    /**
     * Sets the drive gains for all modules.
     *
     * @param slot The slot number to set the gains for.
     * @param gains The SlotConfigs containing the gains.
     */
    private void setDriveGains(int slot, SlotConfigs gains) {
        for (var module : modules_) {
            module.setDriveGains(slot, gains);
        }
    }

    /**
     * Sets the steer gains for all modules.
     *
     * @param gains The SlotConfigs containing the steer gains.
     */
    private void setSteerGains(SlotConfigs gains) {
        for (var module : modules_) {
            module.setSteerGains(gains);
        }
    }
}
