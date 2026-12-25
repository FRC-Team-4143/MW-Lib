package com.marswars.mechanisms;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.SlotConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.configs.TalonFXSConfigurator;
import com.ctre.phoenix6.controls.StrictFollower;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.hardware.core.CoreTalonFX;
import com.ctre.phoenix6.hardware.traits.CommonTalon;
import com.ctre.phoenix6.signals.MotorArrangementValue;

import org.wpilib.framework.RobotBase;

import com.marswars.logging.MwLog;
import com.marswars.mechanisms.MotorConfig.TalonMotorType;
import com.marswars.subsystem.SubsystemIoBase;
import com.marswars.util.TunablePid;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;
import java.util.function.DoubleConsumer;
import java.util.function.Function;

/**
 * Base class for mechanism IO implementations with common motor configuration helpers.
 * Provides motor configuration helpers for CTRE TalonFX motor controllers.
 */
public abstract class MechBase implements SubsystemIoBase {

    /** Container for constructed motor controllers and their status signals. */
    public class ConstructedMotors {
        public CommonTalon motors[];
        public BaseStatusSignal signals[];
    }

    private String mech_name_;
    private String logging_prefix_ = "Subsystem/Unknown/";

    protected final boolean IS_SIM;

    /**
     * Creates a new mechanism base
     * @param logging_prefix the logging prefix for this mechanism
     */
    public MechBase(String logging_prefix) {
        this(logging_prefix, null);
    }

    /**
     * Creates a new mechanism base with a specified mechanism name
     * @param logging_prefix the logging prefix for this mechanism
     * @param mech_name the name of the mechanism (used for mutliple instances of the same mech).
     *     Empty logs straight under the prefix, for a mechanism that is the whole subsystem.
     */
    public MechBase(String logging_prefix, String mech_name) {
        // Identify the mecahnism name
        if(mech_name == null){
            String name = this.getClass().getSimpleName();
            name = name.substring(name.lastIndexOf('.') + 1);
            if (name.endsWith("Mech")) {
                name = name.substring(0, name.length() - "Mech".length());
            }
            mech_name_ = name;
        } else {
            mech_name_ = mech_name;
        }
        

        // identiy if we are in simulation
        IS_SIM = RobotBase.isSimulation();
        logging_prefix_ = logging_prefix;
    }

    /**
     * Get the logging key for this mechanism.
     *
     * @return the logging key
     */
    public String getLoggingKey() {
        if (mech_name_.isEmpty()) {
            return logging_prefix_;
        }
        return logging_prefix_ + mech_name_ + "/";
    }

    /**
     * Get the name of the mechanism.
     *
     * @return the name of the mechanism
     */
    public String getMechName() {
        return mech_name_;
    }

    /**
     * Configures the TalonFX motors based on the given motor configs
     *
     * @param motor_configs the list of motor configs
     * @param sensor_to_mech_ratio the sensor to mechanism ratio
     * @param configMaster a function to modify the master motor config before applying it
     * @return the constructed motors and their signals
     */
    public ConstructedMotors configMotors(
            List<MotorConfig> motor_configs,
            double sensor_to_mech_ratio,
            Function<MotorConfig, MotorConfig> configMaster) {
        // throw a fit if we don't have any motors
        if (motor_configs == null || motor_configs.size() == 0) {
            throw new IllegalArgumentException("Motor configs is null or empty");
        }
        ConstructedMotors constructed = new ConstructedMotors();
        List<BaseStatusSignal> all_signals_list = new ArrayList<>();
        constructed.motors = new CommonTalon[motor_configs.size()];
        for (int i = 0; i < motor_configs.size(); i++) {
            MotorConfig cfg = motor_configs.get(i);
            if (cfg.canbus_name == null || cfg.canbus_name.isEmpty()) {
                throw new IllegalArgumentException("Motor canbus name is null or empty");
            }

            if(cfg.isFXS()){
                constructed.motors[i] = new TalonFXS(cfg.can_id, new CANBus(cfg.canbus_name));

            } else{
                constructed.motors[i] = new TalonFX(cfg.can_id, new CANBus(cfg.canbus_name));
            }

            ArrayList<BaseStatusSignal> motor_signals = new ArrayList<>();

            // Apply configs to ALL motors (both master and followers)
            // Also force the gear ratio to be correct and apply the configuration
            if (cfg.isFXS()) {
                TalonFXSConfiguration fxsConfig = cfg.getAsFXSConfig();
                fxsConfig.ExternalFeedback.SensorToMechanismRatio = sensor_to_mech_ratio;

                if(cfg.motor_type == TalonMotorType.NEO_550){
                    fxsConfig.Commutation.MotorArrangement = MotorArrangementValue.NEO550_JST;
                } else if(cfg.motor_type == TalonMotorType.MINION){
                    fxsConfig.Commutation.MotorArrangement = MotorArrangementValue.Minion_JST;
                } else {
                    throw new IllegalArgumentException("Motor type: " + cfg.motor_type.toString() + " not supported with FXS");

                }
                ((TalonFXS) constructed.motors[i]).getConfigurator().apply(fxsConfig);
            } else {
                TalonFXConfiguration fxConfig = cfg.getAsFXConfig();
                fxConfig.Feedback.SensorToMechanismRatio = sensor_to_mech_ratio;
                ((TalonFX) constructed.motors[i]).getConfigurator().apply(fxConfig);
            }

            // Only register position/velocity signals for the master motor (the first one)
            if (i == 0) {
                motor_signals.add(constructed.motors[i].getPosition());
                motor_signals.add(constructed.motors[i].getVelocity());
            } else {
                // make the rest of the motors followers
                constructed.motors[i].setControl(
                        new StrictFollower(constructed.motors[0].getDeviceID()));
            }

            motor_signals.add(constructed.motors[i].getMotorVoltage());
            motor_signals.add(constructed.motors[i].getSupplyCurrent());
            motor_signals.add(constructed.motors[i].getDeviceTemp());

            // Optimize bus usage to the signals we want
            for (BaseStatusSignal s : motor_signals) {
                s.setUpdateFrequency(50); // 50 Hz update rate
            }
            constructed.motors[i].optimizeBusUtilization();

            // keep a master list of signals for refreshing later
            all_signals_list.addAll(motor_signals);
        }

        // convert the list to an array for easy access
        constructed.signals = new BaseStatusSignal[all_signals_list.size()];
        constructed.signals = all_signals_list.toArray(constructed.signals);

        return constructed;
    }
    

    /**
     * Configures the motors based on the given motor configs.
     *
     * @param motor_configs the list of motor configs
     * @param sensor_to_mech_ratio the sensor to mechanism ratio
     * @return the constructed motors and their signals
     */
    public ConstructedMotors configMotors(
            List<MotorConfig> motor_configs, double sensor_to_mech_ratio) {
        return configMotors(motor_configs, sensor_to_mech_ratio, null);
    }

    /**
     * Publishes tunable gains and setpoints for the control modes this mechanism uses: those with
     * a non-zero gain in its config. To tune a new mode from the dashboard, first give it a small
     * gain in the constants. Duty cycle is always published, and last, so the mechanism starts in
     * duty cycle mode at 0.
     *
     * @param modes the closed-loop modes the mechanism supports
     * @param duty_cycle_setpoint sets the duty cycle target
     */
    protected void publishTunables(List<TunableMode> modes, DoubleConsumer duty_cycle_setpoint) {
        for (TunableMode mode : modes) {
            if (TunablePid.hasGains(mode.gains())) {
                String key = getLoggingKey() + mode.name() + "Gains";
                mode.publish_gains().accept(key);
                MwLog.tunable(key + "/Setpoint", 0.0, mode.setpoint());
            }
        }
        MwLog.tunable(getLoggingKey() + "DutyCycle/Setpoint", 0.0, duty_cycle_setpoint);
    }

    /**
     * A closed-loop control mode that can be tuned from the dashboard.
     *
     * @param name Position, Velocity or Current
     * @param gains the configured gains
     * @param publish_gains publishes the gains as tunables under the key it is given
     * @param setpoint sets the mode's target
     */
    protected record TunableMode(
            String name,
            SlotConfigs gains,
            Consumer<String> publish_gains,
            DoubleConsumer setpoint) {}

    /**
     * Applies the given current limits to each of the provided motors.
     *
     * @param currentLimits the current limit configuration to apply
     * @param motors the motors to configure; each must be a {@link TalonFX} or {@link TalonFXS}
     * @throws IllegalArgumentException if a motor is not a supported type for current limiting
     */
    protected void setMotorCurrentLimit(CurrentLimitsConfigs currentLimits, CommonTalon[] motors) {
        for (int i = 0; i< motors.length; i++) {
            if (motors[i] instanceof TalonFX) {
                ((TalonFX) motors[i]).getConfigurator().apply(currentLimits);
            } else if (motors[i] instanceof TalonFXS) {
                ((TalonFXS) motors[i]).getConfigurator().apply(currentLimits);
            } else {
                throw new IllegalArgumentException("Unsupported motor type for current limiting");
            }
        }
    }   
}
