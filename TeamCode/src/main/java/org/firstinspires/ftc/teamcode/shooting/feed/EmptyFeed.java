package org.firstinspires.ftc.teamcode.shooting.feed;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Tells when the robot has run out of balls during a shot: the feed has run {@link #EMPTY_FEED_S} with the button
 * held and no ball has left. The count is then set to 0.
 *
 * <p>A count left too high costs a ball every cycle: the next load reaches 4 one ball early and the intake turns
 * backward. On 1 Dec (Main_log 163029) 13 of 46 bursts ended at 1 or 2 with the robot empty, where two balls had
 * left as one or a ball had been counted twice going in. Between balls of a burst the feed ran 0.47 s at most (109
 * gaps); after the last ball of those 13 it ran 0.43-1.47 s, and 0.6 s catches 11 of them. Wrong the other way (a
 * ball still inside, count 0) corrects itself: the 4th ball held in the beam still shows the stack is full.
 */
@Configurable
public final class EmptyFeed {
  public static double EMPTY_FEED_S = 0.6;

  private double fedS;
  private double lastS = Double.NaN;

  /**
   * @param shooting the shot's button is held
   * @param feeding  the feed is running this loop
   * @param ballLeft a ball was seen leaving this loop
   * @return true on each loop the feed has run long enough with nothing leaving
   */
  public boolean update(double nowS, boolean shooting, boolean feeding, boolean ballLeft) {
    double dt = Double.isNaN(lastS) ? 0 : Math.max(0, nowS - lastS);
    lastS = nowS;
    if (!shooting || ballLeft) {
      fedS = 0;
      return false;
    }
    if (feeding) {
      fedS += dt;
    }
    return fedS >= EMPTY_FEED_S;
  }
}
