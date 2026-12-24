package com.marswars.swerve_lib;

import com.marswars.regions.Origin;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Rotation2d;

/**
 * The direction the driver faces, used as "forward" for operator-perspective driving. These
 * constants are for blue-corner coordinates; {@link #forward} works in either field frame.
 */
public enum OperatorPerspective {
    BLUE_ALLIANCE(Rotation2d.fromDegrees(0.0)),
    RED_ALLIANCE(Rotation2d.fromDegrees(180.0));

    private OperatorPerspective(Rotation2d heading) {
        this.heading = heading;
    }

    public final Rotation2d heading;

    /**
     * The field heading a driver faces. With {@link Origin#CENTER} (WPILib 2027's frame) +x points
     * toward blue, so blue faces 180 degrees and red faces 0: the opposite of the blue corner.
     *
     * @param alliance the driver's alliance
     * @param origin the frame the robot's poses are in
     * @return the heading from the driver's wall into the field
     */
    public static Rotation2d forward(Alliance alliance, Origin origin) {
        boolean along_positive_x = (alliance == Alliance.BLUE) == (origin == Origin.BLUE_CORNER);
        return along_positive_x ? BLUE_ALLIANCE.heading : RED_ALLIANCE.heading;
    }
}
