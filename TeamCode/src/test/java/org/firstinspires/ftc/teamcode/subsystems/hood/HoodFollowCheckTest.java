package org.firstinspires.ftc.teamcode.subsystems.hood;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class HoodFollowCheckTest {
  private static int rev(double motorTicks) {
    return (int) Math.round(motorTicks / HoodGeometry.MOTOR_PER_REV);
  }

  @Test public void deadRevIsCaughtWithinOneWindow() {
    // 085313: the REV read 0 to 3 throughout while the motor ran up
    HoodFollowCheck check = new HoodFollowCheck();
    assertFalse(check.update(0, 0));
    assertFalse(check.update(3, 59));
    assertTrue(check.update(3, 75));
  }

  @Test public void matchedTravelWithBacklashNeverFires() {
    HoodFollowCheck check = new HoodFollowCheck();
    check.update(0, 0);
    // Up 500 ticks, then down with 16 ticks of backlash before the REV turns, in 5-tick steps
    for (int m = 0; m <= 500; m += 5) {
      assertFalse(check.update(rev(m), m));
    }
    for (int m = 500; m >= 0; m -= 5) {
      assertFalse(check.update(rev(Math.min(500, m + 16)), m));
    }
  }

  @Test public void partialSlipAboveTheShareIsLeftToTheGuard() {
    HoodFollowCheck check = new HoodFollowCheck();
    check.update(0, 0);
    for (int m = 0; m <= 300; m += 10) {
      assertFalse(check.update(rev(m * 0.6), m));
    }
  }

  @Test public void revMovingAgainstTheMotorFires() {
    HoodFollowCheck check = new HoodFollowCheck();
    check.update(0, 0);
    assertTrue(check.update(rev(-20), 60));
  }

  @Test public void standingStillNeverFires() {
    HoodFollowCheck check = new HoodFollowCheck();
    for (int i = 0; i < 100; i++) {
      assertFalse(check.update(1234, 56));
    }
  }

  @Test public void theHoodLoopsCheckWaitsForASecondStretch() {
    // 085313 again, as the hood's own loop sees it: caught within two stretches, still far from the top
    HoodFollowCheck check = new HoodFollowCheck(2);
    assertFalse(check.update(0, 0));
    assertFalse(check.update(3, 75)); // One stretch short: could be the motor's count running late
    assertFalse(check.update(3, 130));
    assertTrue(check.update(3, 140)); // A second in a row: the REV is not following
  }

  @Test public void aMotorCountRunningLateAtTheEndOfAMoveDoesNotFireInTheHoodLoop() {
    // The REV's count is fresh and the motor's a main loop old: the REV stops at the end of a fast move while the
    // motor's count still has a stretch to go. On 1 Dec this re-homed the hood 17 times in 24 minutes
    HoodFollowCheck check = new HoodFollowCheck(2);
    check.update(0, 0);
    assertFalse(check.update(rev(200), 140));
    assertFalse(check.update(rev(400), 340));
    assertFalse(check.update(rev(400), 400)); // The motor's count catches up 60 ticks with the REV already there
    for (int i = 0; i < 20; i++) {
      assertFalse(check.update(rev(400), 400));
    }
    assertFalse(check.update(rev(340), 330)); // And the next move follows as it should
    // One stretch alone does fire the main loop's check, whose counts are read together
    HoodFollowCheck together = new HoodFollowCheck();
    together.update(rev(400), 340);
    assertTrue(together.update(rev(400), 400));
  }
}
