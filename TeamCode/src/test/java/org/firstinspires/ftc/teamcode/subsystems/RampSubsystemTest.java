package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class RampSubsystemTest {
  private static double sentUs(double position) {
    return RampSubsystem.PWM_LOWER_US + position * (RampSubsystem.PWM_UPPER_US - RampSubsystem.PWM_LOWER_US);
  }

  @Test public void eachPositionSendsThePulseFoundOnTheRobot() {
    assertEquals(RampSubsystem.STOWED_US, sentUs(RampSubsystem.positionFor(false)), 0.5);
    assertEquals(RampSubsystem.DEPLOYED_US, sentUs(RampSubsystem.positionFor(true)), 0.5);
  }

  @Test public void thePulsesAreWithinTheGobildaServosTravel() {
    assertEquals(0.0, RampSubsystem.toPosition(500), 1e-9);
    assertEquals(1.0, RampSubsystem.toPosition(2500), 1e-9);
    assertEquals(0.5, RampSubsystem.toPosition(1500), 1e-9);
  }
}
