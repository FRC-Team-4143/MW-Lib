package com.marswars.logging;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import choreo.trajectory.SwerveSample;
import choreo.trajectory.Trajectory;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.marswars.auto.ChoreoTrajectory;
import com.marswars.mechanisms.ArmMech;
import com.marswars.mechanisms.ElevatorMech;
import com.marswars.mechanisms.FlywheelMech;
import com.marswars.mechanisms.MechBase;
import com.marswars.mechanisms.MotorConfig;
import com.marswars.mechanisms.MotorConfig.TalonMotorType;
import com.marswars.mechanisms.RollerMech;
import com.marswars.proxy_server.ProxyServerThread;
import com.marswars.swerve_lib.PhoenixOdometryThread;
import com.marswars.swerve_lib.SharedTestSwerve;
import com.marswars.swerve_lib.SwerveStates;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

/** Runs the swerve and every mechanism, then checks the tree of keys they really logged. */
class LogTreeTest {
    private static final String TEST_MECHS = "Subsystem/Test/";
    private static List<String> keys;

    @BeforeAll
    static void runEverything() {
        assertTrue(HAL.initialize());
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.setDsAttached(true);
        DriverStationSim.notifyNewData();
        LogKeyAudit.start();

        SharedTestSwerve.SwerveSubsystem swerve = SharedTestSwerve.get();
        swerve.setOperatorForwardDirection(Rotation2d.PI);
        var samples =
                List.of(
                        new SwerveSample(
                                0, 0, 0, 0, 0, 0, 0, 0, 0, 0, new double[4], new double[4]),
                        new SwerveSample(
                                2, 0, 0, 0, 0, 0, 0, 0, 0, 0, new double[4], new double[4]));
        swerve.setDesiredChoreoTrajectory(
                new ChoreoTrajectory(
                        new Trajectory<>("still", samples, List.of(), List.of()), false));
        for (SwerveStates state : SwerveStates.values()) {
            swerve.setWantedState(state);
            tick(swerve);
        }
        SharedTestSwerve.pov = Optional.of(Rotation2d.CCW_PI_2);
        swerve.setWantedState(SwerveStates.FIELD_CENTRIC);
        tick(swerve);
        SharedTestSwerve.pov = Optional.empty();
        PhoenixOdometryThread.getInstance().getSwerveSamples();
        ProxyServerThread.getInstance().getLatestTagSolutions();

        List<MechBase> mechs =
                List.of(
                        new ArmMech(TEST_MECHS, "Arm", motor(21, 0), 10, 0.5, 2, 0, 2),
                        new ElevatorMech(TEST_MECHS, "Elevator", motor(22, 0), 10, 0.02, 2, 1, 1.0),
                        new FlywheelMech(TEST_MECHS, "Flywheel", motor(23, 1), 1, 0.01, 0.05),
                        new RollerMech(TEST_MECHS, "Roller", motor(24, -1), 1));
        for (MechBase mech : mechs) {
            mech.readInputs(0.0);
            mech.writeOutputs(0.0);
            mech.logData();
        }
        keys = LogKeyAudit.keys();
    }

    @AfterAll
    static void stop() {
        LogKeyAudit.stop();
        DriverStationSim.resetData();
    }

    private static void tick(SharedTestSwerve.SwerveSubsystem swerve) {
        swerve.getIos().forEach(io -> io.readInputs(0.0));
        swerve.update(0.0);
        swerve.getIos().forEach(io -> {
            io.writeOutputs(0.0);
            io.logData();
        });
    }

    /** One motor with a gain in the given slot, or in none for -1. */
    private static List<MotorConfig> motor(int can_id, int slot) {
        TalonFXConfiguration config = new TalonFXConfiguration();
        if (slot == 0) {
            config.Slot0.kP = 1.0;
        } else if (slot == 1) {
            config.Slot1.kP = 1.0;
        }
        MotorConfig motor = new MotorConfig();
        motor.can_id = can_id;
        motor.canbus_name = "rio";
        motor.motor_type = TalonMotorType.X60;
        motor.apply(config);
        return List.of(motor);
    }

    @Test
    void everyKeyIsClean() {
        assertEquals(List.of(), LogKeyAudit.problems());
    }

    @Test
    void swerveIsGroupedByTopic() {
        for (String key :
                List.of(
                        "RealOutputs/Subsystem/Swerve/State",
                        "RealOutputs/Subsystem/Swerve/Chassis/Measured",
                        "RealOutputs/Subsystem/Swerve/Chassis/Setpoint",
                        "RealOutputs/Subsystem/Swerve/Modules/Measured",
                        "RealOutputs/Subsystem/Swerve/Driver/JoystickRaw",
                        "RealOutputs/Subsystem/Swerve/Driver/PovRequest",
                        "RealOutputs/Subsystem/Swerve/Driver/Forward",
                        "RealOutputs/Subsystem/Swerve/Choreo/Sample/Pose",
                        "RealOutputs/Subsystem/Swerve/RotationLock/Rotation",
                        "RealOutputs/Subsystem/Swerve/TractorBeam/DesiredPose",
                        "Subsystem/Swerve/OdometrySamples/Timestamps",
                        "Vision/TagSolutions/Timestamps")) {
            assertTrue(keys.contains(key), "missing " + key + " in\n" + String.join("\n", keys));
        }
        for (String folder :
                List.of("Subsystem/Swerve/Module0/Inputs/", "Subsystem/Swerve/Gyro/Inputs/")) {
            assertTrue(keys.stream().anyMatch(key -> key.startsWith(folder)), folder);
        }
    }

    @Test
    void onlyGainsInUseAreTunable() {
        assertTunable("Arm", "PositionGains");
        assertTunable("Elevator", "PositionGains");
        assertTunable("Flywheel", "VelocityGains");
        assertTunable("Roller");
    }

    /** Every mechanism also has a duty cycle setpoint. */
    private static void assertTunable(String mech, String... gain_groups) {
        List<String> groups =
                keys.stream()
                        .filter(key -> key.startsWith("Tuning/" + TEST_MECHS + mech + "/"))
                        .map(key -> key.split("/")[4])
                        .distinct()
                        .sorted()
                        .toList();
        List<String> expected = new ArrayList<>(List.of(gain_groups));
        expected.add("DutyCycle");
        expected.sort(null);
        assertEquals(expected, groups);
    }
}
