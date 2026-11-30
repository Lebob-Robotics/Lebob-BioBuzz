package org.firstinspires.ftc.teamcode.vision;

import java.util.ArrayList;
import java.util.Collections;
import java.util.List;

/**
 * Sees a Hive begin to tip, from the height of its up Cell's tags. A tipping Cell sinks slowly at first: on 30 Nov
 * the near Cell's tags sat at 1.275 m, three agreeing to a few millimetres, then fell 3 cm in the 0.8 s before the
 * robot turned away, still inside the up Cell's band ({@link VisionConstants#Z_TOL_M}), so the tags never showed the
 * tip and the Solo Auto's check, with no tag readable after it, went by a ball count that was short.
 */
final class SinkWatch {
  private final List<Double> first = new ArrayList<>();
  private double restM = Double.NaN;
  private int lowFrames;
  private int sinks;

  /** One frame's height of the up Cell's tags (their median), from a robot slow enough for the tags to be used. */
  void onFrame(double heightM) {
    if (Double.isNaN(restM)) { // Where the Cell sits is measured, not the CAD's: the tags read 1 cm above it
      first.add(heightM);
      if (first.size() >= VisionConstants.SINK_REST_FRAMES) {
        restM = median(first);
      }
      return;
    }
    if (heightM >= restM - VisionConstants.SINK_M) {
      lowFrames = 0;
    } else if (++lowFrames >= VisionConstants.SINK_FRAMES) {
      sinks++;
      reset(); // Rest height again from the next frames: a Cell that did not tip after all can be seen to sink again
    }
  }

  /** Forgets where the Cell sat, as when the Hive has tipped and the other Cell is up. Sinks seen are kept. */
  void reset() {
    first.clear();
    restM = Double.NaN;
    lowFrames = 0;
  }

  /** How many times the up Cell has been seen to sink. */
  int sinks() {
    return sinks;
  }

  static double median(List<Double> values) {
    List<Double> sorted = new ArrayList<>(values);
    Collections.sort(sorted);
    int n = sorted.size();
    return n % 2 == 1 ? sorted.get(n / 2) : (sorted.get(n / 2 - 1) + sorted.get(n / 2)) / 2;
  }
}
