package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class CountedShotTest {
  private final CountedShot c = new CountedShot();

  private void click(double nowS) {
    c.update(nowS, true, false);
    c.update(nowS + 0.02, false, false);
  }

  @Test public void eachClickAsksForOneBall() {
    assertEquals(CountedShot.Event.CLICK, c.update(0.0, true, false));
    assertEquals(CountedShot.Event.NONE, c.update(0.02, true, false)); // Held down is still one click
    c.update(0.04, false, false);
    click(0.2);
    click(0.4);
    assertEquals(3, c.left());
    assertTrue(c.feedHeld());
  }

  @Test public void shootsExactlyTheClicksThenStops() {
    click(0.0);
    click(0.2);
    c.ballOut(1.0);
    assertEquals(1, c.left());
    assertTrue(c.active());
    c.ballOut(2.0);
    assertFalse(c.active());
    c.ballOut(3.0); // A dip with nothing asked for changes nothing
    assertEquals(0, c.left());
  }

  @Test public void theFeedLetsGoForOneLoopAfterEachBall() {
    click(0.0);
    click(0.2);
    c.ballOut(1.0);
    assertTrue(c.feedHeld()); // The loop the ball left
    c.update(1.02, false, false);
    assertFalse(c.feedHeld()); // The gap: the gate starts afresh
    assertTrue(c.active()); // Still aiming and holding the spot
    c.update(1.04, false, false);
    assertTrue(c.feedHeld());
  }

  @Test public void aClickMidShotAddsABall() {
    click(0.0);
    c.ballOut(1.0);
    assertFalse(c.active());
    click(1.5);
    assertEquals(1, c.left());
  }

  @Test public void clicksPastTheMostTheRobotHoldsDoNotCount() {
    for (int i = 0; i < 6; i++) {
      click(i * 0.2);
    }
    assertEquals(DriverConstants.COUNTED_SHOT_MAX_BALLS, c.left());
  }

  @Test public void theDriverTakingOverEndsIt() {
    click(0.0);
    click(0.2);
    c.update(0.5, false, true);
    assertFalse(c.active());
    assertEquals(CountedShot.Event.NONE, c.update(0.6, true, true)); // No click counts while they hold it
    assertFalse(c.active());
  }

  @Test public void givesUpWhenNoBallComesOut() {
    click(0.0);
    click(0.2);
    c.ballOut(1.0);
    double t = 1.0 + DriverConstants.COUNTED_SHOT_TIMEOUT_S;
    assertEquals(CountedShot.Event.NONE, c.update(t - 0.1, false, false));
    assertEquals(CountedShot.Event.GAVE_UP, c.update(t, false, false));
    assertFalse(c.active());
    assertEquals(CountedShot.Event.NONE, c.update(t + 0.02, false, false)); // Says so once
  }
}
