package org.firstinspires.ftc.teamcode.shooting.feed;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

/** A feed that runs on with nothing leaving means the robot is empty, whatever the count says. */
public class EmptyFeedTest {
  private final EmptyFeed empty = new EmptyFeed();

  private boolean run(double fromS, double toS, boolean shooting, boolean feeding) {
    boolean out = false;
    for (double t = fromS; t <= toS + 1e-9; t += 0.05) {
      out = empty.update(t, shooting, feeding, false);
    }
    return out;
  }

  @Test public void theFeedRunningOnWithNoBallIsEmpty() {
    assertFalse(run(0, 0.5, true, true));
    assertTrue(run(0.55, 0.7, true, true));
  }

  @Test public void aBallLeavingStartsTheWaitAgainSoTheGapsInABurstAreNotEmpty() {
    double t = 0;
    for (int ball = 0; ball < 4; ball++) {
      assertFalse(run(t, t + 0.45, true, true)); // The longest gap seen between balls was 0.47 s of feeding
      t += 0.5;
      assertFalse(empty.update(t, true, true, true));
      t += 0.05;
    }
    assertTrue(run(t, t + 0.65, true, true)); // After the last one it runs on: empty
  }

  @Test public void onlyTimeTheFeedRunsCountsNotThePausesWaitingForTheWheels() {
    assertFalse(run(0, 0.4, true, true));
    assertFalse(run(0.45, 3.0, true, false)); // Wheels recovering: nothing is being pushed out
    assertTrue(run(3.05, 3.3, true, true));
  }

  @Test public void lettingGoOfTheButtonStartsTheWaitAgain() {
    assertFalse(run(0, 0.5, true, true));
    assertFalse(run(0.55, 0.6, false, false));
    assertFalse(run(0.65, 1.1, true, true));
  }
}
