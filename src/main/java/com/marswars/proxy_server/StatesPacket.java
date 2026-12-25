package com.marswars.proxy_server;

import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import com.marswars.proxy_server.proto.ModuleStatesProto;

/**
 * Packet handler for swerve drive module state data.
 * Provides functionality to parse incoming packets containing
 * the current state of all swerve modules.
 */
public abstract class StatesPacket implements Packet {

    /**
     * Data structure containing swerve module state information.
     */
    public static class ModuleStatesData {
        /** Array of swerve module states (4 modules) */
        public final SwerveModuleVelocity[] moduleStates;
        /** Timestamp when the states were recorded */
        public final Timestamp timestamp;

        public ModuleStatesData(SwerveModuleVelocity[] moduleStates, Timestamp timestamp) {
            this.moduleStates = moduleStates.clone();
            this.timestamp = timestamp;
        }
    }

    /**
     * Converts a received module states message.
     *
     * @param msg the module states payload of a received envelope
     * @return ModuleStatesData object with parsed information
     */
    public static ModuleStatesData fromProto(ModuleStatesProto.ModuleStates msg) {
        SwerveModuleVelocity[] states = new SwerveModuleVelocity[msg.getModules().length()];
        for (int i = 0; i < states.length; i++) {
            ModuleStatesProto.SwerveModuleVelocity module = msg.getModules().get(i);
            states[i] = new SwerveModuleVelocity(module.getSpeedMps(), new Rotation2d(module.getAngleRad()));
        }
        return new ModuleStatesData(states, Timestamp.fromProto(msg.getStamp()));
    }
}
