package org.firstinspires.ftc.teamcode.subsystems.hood;

/**
 * Checks that the REV moves with the hood motor: over each stretch of {@link #WINDOW_MOTOR_TICKS} of motor
 * travel the REV must move at least {@link #SHARE} as far, the same way. Both are on the pinion, 1:1
 * through the belt, so a REV that falls behind this far is unplugged, loose on its shaft, or the belt is
 * skipping wholesale. Either way the REV no longer says where the hood is, and driving on it ran the hood
 * past its top.
 *
 * <p>60 ticks clears reversal backlash (16) and cross-hub read skew; only real failures fall short.
 *
 * <p>The hood's own loop asks for two stretches in a row. The motor's count reaches it through the
 * main loop's bulk cache, up to a main loop (about 65 ms) older than the REV's: at the end of a fast move the REV has
 * stopped while the old motor count still runs on for a stretch. One stretch alone re-homed the hood, about a second
 * each time, 17 times in 24 minutes of TeleOp on 1 Dec with the two counts within 0.06 of a pinion turn every time.
 * A REV that really is not following falls short stretch after stretch.
 */
final class HoodFollowCheck {
  static final int WINDOW_MOTOR_TICKS = 60;
  static final double SHARE = 0.25;

  private final int windows; // Stretches in a row the REV must fall short over

  /** One stretch is enough: for counts read together (the main loop's, from one bulk read each). */
  HoodFollowCheck() {
    this(1);
  }

  HoodFollowCheck(int windows) {
    this.windows = windows;
  }

  private boolean anchored;
  private int anchorRev;
  private int anchorMotor;
  private int shortWindows; // Stretches in a row the REV fell short over

  void reset() {
    anchored = false;
    shortWindows = 0;
  }

  /** Counts on the same pinion, each against any fixed zero. True once the REV failed to follow a window. */
  boolean update(int revTicks, int motorTicks) {
    if (!anchored) {
      anchored = true;
      anchorRev = revTicks;
      anchorMotor = motorTicks;
      return false;
    }
    int motorMoved = motorTicks - anchorMotor;
    if (Math.abs(motorMoved) < WINDOW_MOTOR_TICKS) {
      return false;
    }
    double revMoved = (revTicks - anchorRev) * HoodGeometry.MOTOR_PER_REV;
    anchorRev = revTicks;
    anchorMotor = motorTicks;
    shortWindows = revMoved * Math.signum(motorMoved) < SHARE * Math.abs(motorMoved) ? shortWindows + 1 : 0;
    return shortWindows >= windows;
  }
}
