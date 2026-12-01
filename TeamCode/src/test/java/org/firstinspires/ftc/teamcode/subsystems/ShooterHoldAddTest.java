package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class ShooterHoldAddTest {
  @Test
  public void addsTheMeasuredShortfallAtEachVoltage() {
    assertEquals(20, ShooterSubsystem.holdAddRpm(13.4, 20, 20), 1e-9);
    assertEquals(56, ShooterSubsystem.holdAddRpm(11.6, 20, 20), 1e-9);
    assertEquals(88, ShooterSubsystem.holdAddRpm(10.0, 20, 20), 1e-9);
  }

  @Test
  public void neverSlowsTheWheelsAndStopsAtTheCap() {
    assertEquals(0, ShooterSubsystem.holdAddRpm(15.0, 20, 20), 1e-9);
    assertEquals(ShooterSubsystem.HOLD_ADD_MAX_RPM, ShooterSubsystem.holdAddRpm(7.0, 20, 20), 1e-9);
  }

  @Test
  public void withNoBatteryReadingAddsOnlyTheFreshBatteryShortfall() {
    assertEquals(20, ShooterSubsystem.holdAddRpm(Double.NaN, 20, 20), 1e-9);
  }

  @Test
  public void zeroForBothIsOff() {
    assertEquals(0, ShooterSubsystem.holdAddRpm(10.0, 0, 0), 1e-9);
  }
}
