package org.firstinspires.ftc.teamcode.robot;

/**
 * The touchpad's counted shot: each click asks for one more ball, and the robot holds its spot and shoots that many
 * as RB's volley does, at the volley's pace, stopping the feed once that many have left. For a Hive a few balls from tipping, where RT's whole load would
 * waste the rest. Clicks during the shot add to it. RT, RB, B, X or a stick pushed to drive end it, as does
 * {@link DriverConstants#COUNTED_SHOT_TIMEOUT_S} with no click and no ball out (an empty robot, or no shot from here).
 */
final class CountedShot {
  /** What a loop's update did, for the rumble. */
  enum Event { NONE, CLICK, GAVE_UP }

  private int left = 0;
  private boolean wasPressed = false;
  private double lastEventS = Double.NaN; // The last click or ball out

  /**
   * @param pressed the touchpad is down
   * @param cancel  the driver took over (RT, RB, B, X or the sticks)
   */
  Event update(double nowS, boolean pressed, boolean cancel) {
    boolean click = pressed && !wasPressed;
    wasPressed = pressed;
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

  /** A ball was seen leaving: one fewer to go. At 0 the shot is over and the feed stops. */
  void ballOut(double nowS) {
    if (left > 0) {
      left--;
      lastEventS = nowS;
    }
  }

  /**
   * The driver means to drive: a stick past {@link DriverConstants#COUNTED_SHOT_TAKEOVER_STICK}. Lower and a thumb
   * resting on the stick ended the shot.
   */
  static boolean sticksTakeOver(double leftX, double leftY, double rightX) {
    return Math.hypot(leftX, leftY) > DriverConstants.COUNTED_SHOT_TAKEOVER_STICK
        || Math.abs(rightX) > DriverConstants.COUNTED_SHOT_TAKEOVER_STICK;
  }

  /** Balls still to shoot. While above 0 the robot aims and holds its spot. */
  int left() { return left; }

  boolean active() { return left > 0; }
}
