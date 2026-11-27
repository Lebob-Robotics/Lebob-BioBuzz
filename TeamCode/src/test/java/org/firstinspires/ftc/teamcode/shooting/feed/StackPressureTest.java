package org.firstinspires.ftc.teamcode.shooting.feed;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.subsystems.IntakeOverloadGuard;
import org.junit.Test;

public class StackPressureTest {
  private static final double DT = 0.05;

  @Test
  public void catches225900sPushBeforeTheBallWentIn() {
    // 13 Nov 225900: from 72.81 s the intake held 4.4-5.8 A; the first ball dipped the wheels at about 73.40
    double[] amps = {5.83, 4.58, 4.45, 4.35, 4.61, 4.82, 4.66, 4.49, 4.60, 4.80};
    StackPressure p = new StackPressure();
    double t = 72.81;
    double packedAt = Double.NaN;
    for (double a : amps) {
      if (p.update(t, true, a) && Double.isNaN(packedAt)) {
        packedAt = t;
      }
      t += DT;
    }
    assertTrue("packed at " + packedAt, packedAt < 73.35);
  }

  @Test
  public void easesA150919StallBeforeTheOverloadGuardTrips() {
    // 24 Nov 150919: one ball in, the intake stalled at the stopped last roller; the guard (8 A for 0.25 s) cut it at
    // 122.34 s
    double[] t = {121.85, 121.94, 121.98, 122.04, 122.09, 122.15, 122.20, 122.25, 122.29, 122.34};
    double[] amps = {1.90, 2.45, 7.00, 8.63, 8.90, 9.83, 10.25, 10.26, 10.11, 9.37};
    StackPressure p = new StackPressure();
    double packedAt = Double.NaN;
    for (int i = 0; i < t.length; i++) {
      if (p.update(t[i], true, amps[i]) && Double.isNaN(packedAt)) {
        packedAt = t[i];
      }
    }
    double guardTripsAt = 122.04 + IntakeOverloadGuard.SEVERE_SECONDS; // first loop at 8 A or more
    assertTrue("packed at " + packedAt, packedAt <= 122.09 && packedAt < guardTripsAt - 0.1);
  }

  @Test
  public void spinningUpIsNotAStall() {
    // 24 Nov 150852 at 91.29 s: LT pressed, a 5.6 A spike as the intake spins up, then free
    double[] amps = {3.33, 5.59, 4.14, 3.42, 3.15, 2.8, 2.7, 2.6, 2.5, 2.7};
    StackPressure p = new StackPressure();
    double t = 0;
    for (double a : amps) {
      assertFalse(p.update(t, true, a));
      t += DT;
    }
  }

  @Test
  public void takingABallInIsNotPacked() {
    StackPressure p = new StackPressure();
    double t = 0;
    for (int i = 0; i < 40; i++, t += DT) {
      double a = i % 8 < 6 ? 6.0 : 2.0; // 0.3 s over the line, then free, again and again
      assertFalse(p.update(t, true, a));
    }
  }

  @Test
  public void onlyWatchesWhileLoading() {
    StackPressure p = new StackPressure();
    double t = 0;
    for (int i = 0; i < 20; i++, t += DT) {
      assertFalse(p.update(t, i % 5 != 0, 5.0)); // Each pause starts it over
    }
    assertFalse(new StackPressure().update(0, true, Double.NaN));
  }

  @Test
  public void theEasedIntakeGoesBackToFullOnceItRunsFree() {
    // 14 Nov 230333 from 1601.0 s: eased against the ball, then free at half power
    double[] amps = {5.2, 5.0, 4.7, 4.9, 5.2, 2.2, 2.4, 2.1, 2.0, 1.8, 1.7, 1.5, 1.6};
    StackPressure p = new StackPressure();
    double t = 0;
    double freeAt = Double.NaN;
    for (double a : amps) {
      if (p.runningFree(t, true, a) && Double.isNaN(freeAt)) {
        freeAt = t;
      }
      t += DT;
    }
    assertTrue("free at " + freeAt, freeAt >= 0.25 + StackPressure.FREE_S - 1e-9 && freeAt < 0.65);
  }

  @Test
  public void anEasedIntakeStillPushingStaysEased() {
    // 230333 from 1578.9 s: eased, held 3.5-3.8 A (pushing a stack that won't move); and stopped reads 0
    StackPressure p = new StackPressure();
    double t = 0;
    for (int i = 0; i < 30; i++, t += DT) {
      assertFalse(p.runningFree(t, true, 3.5 + (i % 3) * 0.1));
    }
    for (int i = 0; i < 30; i++, t += DT) {
      assertFalse(p.runningFree(t, true, 0.0));
      assertFalse(p.runningFree(t, false, 1.5));
    }
  }
}
