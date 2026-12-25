package com.marswars.util;

import org.wpilib.driverstation.DriverStationErrors;
import java.io.IOException;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.system.Filesystem;

public abstract class TagLayouts {
    /**
     * Loads a field (tag poses and dimensions) from a JSON file in the deploy directory. The file
     * must be in WPILib 2027's {@link Field} format, not the 2026 AprilTagFieldLayout format.
     *
     * @param path file path relative to the deploy directory
     * @return the field from the file, or the default field if the file cannot be read
     */
    public static Field getTagLayoutFromPath(String path) {
        try {
            return Field.loadFromFile(Filesystem.getDeployDirectory().toPath().resolve(path));
        } catch (IOException e) {
            DriverStationErrors.reportWarning(
                    "Unable to load field file " + path + ", " + Fields.DEFAULT_FIELD + " used",
                    false);
            return Field.loadField(Fields.DEFAULT_FIELD);
        }
    }
}
