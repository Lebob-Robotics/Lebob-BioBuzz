package org.firstinspires.ftc.teamcode.shooting.feed;

import com.bylazar.configurables.annotations.Configurable;

import java.util.ArrayDeque;

/**
 * Tells when a loading ball reaches the spinning flywheels: their speed falls sharply while the target holds
 * still. With the beam breaks gone, that touch is the sign the stack is full. Loading on after it pushed the
 * first ball past the backward-held feeder and shot it.
 */
@Configurable
public class WheelContact {
  public static double WINDOW_S = 0.25;
  /** A fall this big within the window is a ball, not speed control. Shots fed at speed dip about this much. */
  public static double DIP_RPM = 300;
  /**
   * The window's fastest speed must be this near the target either way, so spinning up, or settling back from an
   * overshoot, isn't a touch.
   */
  public static double NEAR_TARGET_RPM = 250;
  /**
   * Nor may it be more than this over the target: wheels coming down from above it aren't touched by a ball. The
   * Scoring Auto's target stepped down while it drove, and the wheels' fall read as a full stack, so it ejected. At
   * rest they wander up to 66 over
   */
  public static double ABOVE_TARGET_RPM = 100;
  /** A target moving more than this within the window isn't held still. */
  public static double TARGET_STEADY_RPM = 100;
  /**
   * And the target must have held within TARGET_STEADY_RPM this long, window included: the wheels have settled on it.
   * At 0.75 it missed a ball pushed out while loading 0.7 s after the target moved (19 Nov 191845).
   */
  public static double TARGET_HELD_S = 0.5;

  private final ArrayDeque<double[]> window = new ArrayDeque<>(); // {t, rpm, target}
  private double heldTargetRpm = Double.NaN;
  private double heldSinceS = Double.NaN;

  /** Returns true on the loop a touch is seen. watching is false whenever loading or steady aiming isn't on. */
  public boolean update(double nowS, boolean watching, double rpm, double targetRpm) {
    if (!Double.isNaN(targetRpm)
        && (Double.isNaN(heldTargetRpm) || Math.abs(targetRpm - heldTargetRpm) > TARGET_STEADY_RPM)) {
      heldTargetRpm = targetRpm;
      heldSinceS = nowS;
    }
    if (!watching || Double.isNaN(rpm) || Double.isNaN(targetRpm)) {
      window.clear();
      return false;
    }
    window.addLast(new double[] {nowS, rpm, targetRpm});
    while (!window.isEmpty() && nowS - window.peekFirst()[0] > WINDOW_S) {
      window.removeFirst();
    }
    double peak = Double.NEGATIVE_INFINITY, lowTarget = Double.POSITIVE_INFINITY, highTarget = Double.NEGATIVE_INFINITY;
    double peakOverTarget = Double.NEGATIVE_INFINITY; // The most the wheels were over their target in the window
    for (double[] s : window) {
      peakOverTarget = Math.max(peakOverTarget, s[1] - s[2]);
      peak = Math.max(peak, s[1]);
      lowTarget = Math.min(lowTarget, s[2]);
      highTarget = Math.max(highTarget, s[2]);
    }
    boolean touch = nowS - heldSinceS >= TARGET_HELD_S && highTarget - lowTarget <= TARGET_STEADY_RPM
        && targetRpm - peak <= NEAR_TARGET_RPM && peak - targetRpm <= ABOVE_TARGET_RPM && peak - rpm >= DIP_RPM
        // And the fall is against the target, not with it: driving at the Hive the target drops and the wheels
        // follow it down, which read as a touch and took a ball off the count (1 Dec: 3690 to 3320 rpm in 0.7 s with
        // the target, twice in one run, while loading on the move)
        && peakOverTarget - (rpm - targetRpm) >= DIP_RPM;
    if (touch) {
      window.clear();
    }
    return touch;
  }
}
