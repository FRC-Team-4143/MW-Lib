package com.marswars.trajgen;

import org.wpilib.math.geometry.Translation2d;

/**
 * A circle on the field that no part of the robot's bumpers may enter.
 *
 * @param center center of the circle in field coordinates, m
 * @param radius radius, m
 */
public record KeepOutCircle(Translation2d center, double radius) {}
