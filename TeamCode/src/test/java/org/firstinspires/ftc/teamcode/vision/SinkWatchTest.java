package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class SinkWatchTest {
  /** 30 Nov 12:35, Solo Auto: the near Cell's tags (median of 34, 35, 36) by the right camera, robot still. */
  private static final double[] RESTING = {1.274, 1.276, 1.275, 1.277, 1.275, 1.274, 1.272, 1.274, 1.272, 1.275};
  private static final double[] TIPPING = {1.271, 1.267, 1.260, 1.256, 1.248, 1.241, 1.230, 1.219};

  @Test
  public void aRestingCellIsNotSinking() {
    SinkWatch watch = new SinkWatch();
    for (int i = 0; i < 5; i++) {
      for (double h : RESTING) {
        watch.onFrame(h);
      }
    }
    assertEquals(0, watch.sinks());
  }

  @Test
  public void seesThe30NovTipBeforeTheRobotTurnedAway() {
    SinkWatch watch = new SinkWatch();
    for (double h : RESTING) {
      watch.onFrame(h);
    }
    int frame = 0;
    for (double h : TIPPING) {
      watch.onFrame(h);
      frame++;
      if (watch.sinks() > 0) {
        break;
      }
    }
    assertEquals(1, watch.sinks());
    assertTrue("by 1.241 m at 5.27 s, the robot turning away at 5.4 s: frame " + frame, frame <= 6);
  }

  @Test
  public void oneLowFrameIsNotASink() {
    SinkWatch watch = new SinkWatch();
    for (double h : RESTING) {
      watch.onFrame(h);
    }
    watch.onFrame(1.24);
    watch.onFrame(1.24);
    watch.onFrame(1.275);
    watch.onFrame(1.24);
    watch.onFrame(1.27);
    assertEquals(0, watch.sinks());
  }

  @Test
  public void aHighFirstFrameDoesNotSetTheRestHeight() {
    // Single tags read up to 1.30 as the robot settled; the rest height is the first frames' median
    SinkWatch watch = new SinkWatch();
    for (double h : new double[] {1.30, 1.275, 1.276, 1.274, 1.275, 1.275, 1.274, 1.276, 1.273, 1.275}) {
      watch.onFrame(h);
    }
    assertEquals(0, watch.sinks());
  }
}
