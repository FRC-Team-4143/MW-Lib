package com.marswars.util;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.tunable.MockTunableBackend;
import org.wpilib.tunable.TunableRegistry;

class RobotIdentityTest {
  private enum Robot {
    ALPHA_BOT,
    BETA_BOT,
    SIM_BOT
  }

  @Test
  void matchesIgnoringCaseAndUnderscores() {
    assertEquals(Robot.BETA_BOT, RobotIdentity.match("BetaBot", Robot.class));
    assertEquals(Robot.SIM_BOT, RobotIdentity.match("SimBot", Robot.class));
    assertEquals(Robot.ALPHA_BOT, RobotIdentity.match("alpha_bot", Robot.class));
  }

  @Test
  void unknownNameDoesNotMatch() {
    assertNull(RobotIdentity.match("GammaBot", Robot.class));
  }

  /** Without a pressable burn button, no robot can be told it isn't the AlphaBot. */
  @Test
  void burnButtonCanBePressedFromTheDashboard() {
    assertTrue(HAL.initialize());
    MockTunableBackend dashboard = new MockTunableBackend();
    TunableRegistry.registerBackend("", dashboard);
    try {
      RobotIdentity.publishBurnButton(() -> {});
      var running = dashboard.getTunable("/SmartDashboard/Config/Burn RobotName/running");
      assertNotNull(running);
      assertTrue(running.getConfig() == null || running.getConfig().isMutable());
    } finally {
      TunableRegistry.reset();
    }
  }
}
