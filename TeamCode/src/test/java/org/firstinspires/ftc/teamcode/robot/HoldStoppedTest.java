package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class HoldStoppedTest {
  @Test
  public void aRobotStillSlowingAfterRbHasNotStopped() {
    // 3 Dec 135124 at 44.4 s: RB at 1.48 m/s, 0.30 m past the spot before it came back
    assertFalse(AimSelector.holdStopped(0.02, 1.48, 1.40));
    assertFalse(AimSelector.holdStopped(0.30, 0.05, 0.10));
  }

  @Test
  public void theAimsOwnSpeedMustHaveCaughtUpToo() {
    // The shot is solved for the low-passed speed, which trails the measured one as the robot stops
    assertFalse(AimSelector.holdStopped(0.05, 0.05, 0.40));
  }

  @Test
  public void aRobotAsItWasWhenThePymbleVolleysFedHasStopped() {
    // The 24 presses made moving fed at 0.09 m/s at most, 0.09 m from the spot at most
    assertTrue(AimSelector.holdStopped(0.09, 0.09, 0.09));
    assertTrue(AimSelector.holdStopped(0.0, 0.0, 0.0)); // Pressed standing still: aimed as before from the first loop
  }
}
