package com.marswars.util;

import org.wpilib.math.linalg.MatBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N2;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.LinearSystem;
import org.wpilib.math.util.Nat;

/** Plant models for simulation that WPILib's {@code Models} class does not provide. */
public final class SimModels {
    private SimModels() {}

    /**
     * A DC motor driving a pure inertia. States are [angle (rad), angular velocity (rad/s)], the
     * input is voltage, and the outputs are the states. This is WPILib 2026's {@code
     * LinearSystemId.createDCMotorSystem}, which WPILib 2027 dropped.
     *
     * @param motor the motor (or gearbox) driving the load
     * @param j moment of inertia of the load, kg·m²
     * @param gearing reduction from motor to load (greater than 1 is a reduction)
     */
    public static LinearSystem<N2, N1, N2> dcMotorSystem(DCMotor motor, double j, double gearing) {
        if (j <= 0.0 || gearing <= 0.0) {
            throw new IllegalArgumentException("j and gearing must be greater than zero");
        }
        return new LinearSystem<>(
                MatBuilder.fill(
                        Nat.N2(),
                        Nat.N2(),
                        0,
                        1,
                        0,
                        -gearing * gearing * motor.Kt / (motor.Kv * motor.R * j)),
                MatBuilder.fill(Nat.N2(), Nat.N1(), 0, gearing * motor.Kt / (motor.R * j)),
                MatBuilder.fill(Nat.N2(), Nat.N2(), 1, 0, 0, 1),
                MatBuilder.fill(Nat.N2(), Nat.N1(), 0, 0));
    }
}
