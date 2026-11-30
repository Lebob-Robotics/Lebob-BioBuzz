package org.firstinspires.ftc.teamcode.robot;

/**
 * The touchpad's counted shot: each click asks for one more ball, and the robot holds its spot and shoots that many
 * aimed standing balls, one at a time, then stops. For a Hive a few balls from tipping, where RT's whole load would
 * waste the rest. Clicks during the shot add to it. RT, RB, B or X end it, as does
 * {@link DriverConstants#COUNTED_SHOT_TIMEOUT_S} with no click and no ball out (an empty robot, or no shot from here).
 */
final class CountedShot {
  /** What a loop's update did, for the rumble. */
  enum Event { NONE, CLICK, GAVE_UP }

  private int left = 0;
  private boolean wasPressed = false;
  private boolean gap = false; // One loop let go after each ball, so the one-ball feed gate starts the next
  private boolean gapNext = false; // A ball left this loop: the next loop is the gap
  private double lastEventS = Double.NaN; // The last click or ball out

  /**
   * @param pressed the touchpad is down
   * @param cancel  the driver took over (RT, RB, B or X)
   */
  Event update(double nowS, boolean pressed, boolean cancel) {
    boolean click = pressed && !wasPressed;
    wasPressed = pressed;
    gap = gapNext;
    gapNext = false;
    if (cancel) {
      left = 0;
      return Event.NONE;
    }
    if (click && left < DriverConstants.COUNTED_SHOT_MAX_BALLS) {
      left++;
      lastEventS = nowS;
      return Event.CLICK;
    }
    if (left > 0 && nowS - lastEventS >= DriverConstants.COUNTED_SHOT_TIMEOUT_S) {
      left = 0;
      return Event.GAVE_UP;
    }
    return Event.NONE;
  }

  /** A ball was seen leaving: one fewer to go, and the feed lets go for a loop before the next. */
  void ballOut(double nowS) {
    if (left > 0) {
      left--;
      lastEventS = nowS;
      gapNext = true;
    }
  }

  /** Balls still to shoot. While above 0 the robot aims and holds its spot. */
  int left() { return left; }

  boolean active() { return left > 0; }

  /** The feed gate's "held": false for the loop after each ball. */
  boolean feedHeld() { return left > 0 && !gap; }
}
