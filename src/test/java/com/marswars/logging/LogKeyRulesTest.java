package com.marswars.logging;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;

import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

class LogKeyRulesTest {
    @ParameterizedTest
    @ValueSource(
            strings = {
                "RealOutputs/Robot/MatchTime",
                "Subsystem/Swerve/Module0/Inputs/Timestamps",
                "Tuning/Subsystem/Shooter/Hood/PositionGains/kP",
                "Vision/Proxy/Client_10.41.43.11_5809/LastPacketTime"
            })
    void cleanKeys(String key) {
        assertNull(LogKeyAudit.problem(key));
    }

    @ParameterizedTest
    @ValueSource(
            strings = {
                "Subsystem/Swerve//Module0ModuleTalonFX",
                "/Robot/State",
                "Robot/State/",
                "Match Time",
                "Subsystem/Swerve/Choreo/sample/DesiredPose",
                "Subsystem/Swerve/Swerve/Chassis"
            })
    void messyKeys(String key) {
        assertNotNull(LogKeyAudit.problem(key));
    }
}
