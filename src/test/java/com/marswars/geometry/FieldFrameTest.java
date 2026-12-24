package com.marswars.geometry;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.marswars.regions.FieldGeometry;
import com.marswars.regions.Origin;
import com.marswars.regions.Symmetry;
import com.marswars.swerve_lib.OperatorPerspective;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.CsvSource;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.Translation2d;

/** Flipping and driver-forward must describe the same physical field in either frame. */
class FieldFrameTest {
  private static final double LENGTH = 16.0;
  private static final double WIDTH = 8.0;

  /** Blue's wall is at x = 0 from the blue corner, and at x = +8 from the center. */
  @ParameterizedTest
  @EnumSource(Origin.class)
  void driversFaceAwayFromTheirOwnWall(Origin origin) {
    FieldGeometry field = new FieldGeometry(LENGTH, WIDTH, Symmetry.ROTATIONAL, origin);
    for (Alliance alliance : new Alliance[] {Alliance.BLUE, Alliance.RED}) {
      double wall = alliance == Alliance.BLUE ? 0.0 : LENGTH;
      Translation2d at_wall = new Translation2d(field.fromBlueCornerX(wall), 0.0);
      Translation2d step =
          at_wall.plus(new Translation2d(1.0, OperatorPerspective.forward(alliance, origin)));
      assertEquals(
          1.0, Math.abs(field.toBlueCornerX(step.getX()) - wall), 1e-9, alliance + " step size");
      double toward_middle = Math.abs(field.toBlueCornerX(step.getX()) - LENGTH / 2);
      assertEquals(LENGTH / 2 - 1.0, toward_middle, 1e-9, alliance + " must drive into the field");
    }
  }

  @ParameterizedTest
  @CsvSource({
    "BLUE_CORNER, ROTATIONAL", "BLUE_CORNER, MIRRORED", "CENTER, ROTATIONAL", "CENTER, MIRRORED"
  })
  void posesFlipLikeRegions(Origin origin, Symmetry symmetry) {
    FieldGeometry field = new FieldGeometry(LENGTH, WIDTH, symmetry, origin);
    AllianceFlipUtil.configureFieldGeometry(field);
    Translation2d point = new Translation2d(field.fromBlueCornerX(2.0), field.fromBlueCornerY(1.0));

    Translation2d flipped = AllianceFlipUtil.apply(point);

    assertEquals(field.flipX(2.0), field.toBlueCornerX(flipped.getX()), 1e-9);
    assertEquals(field.flipY(1.0), field.toBlueCornerY(flipped.getY()), 1e-9);
  }
}
