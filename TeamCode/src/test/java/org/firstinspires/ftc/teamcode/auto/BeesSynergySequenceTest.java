package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.BeesSynergySequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.junit.Test;

public class BeesSynergySequenceTest {
  private static final double DT = 0.02;
  private final BeesSynergySequence seq = new BeesSynergySequence(0);
  private double t = 0;

  /** Every drive arrives 0.5 s after its step starts; the robot is empty, so the volley ends. */
  private void runTo(Step target, double limitS) {
    double stepStart = t;
    Step was = seq.step();
    while (seq.step() != target) {
      t += DT;
      if (seq.step() != was) {
        was = seq.step();
        stepStart = t;
      }
      seq.update(t, t - stepStart >= 0.5, false, true, false);
      assertTrue("stuck in " + seq.step() + " before " + target + " at " + t, t < limitS);
    }
  }

  @Test
  public void shootsThePreloadsTakesTheGardenThenStopsAtTheSpotForGood() {
    seq.takeNewStep();
    assertEquals(Step.SHOOT_PRELOAD, seq.step());
    assertFalse("not before it has stopped", seq.shoot(t));
    assertFalse(seq.intake());
    for (Step s : new Step[] {Step.FACE_GARDEN, Step.ONTO_GARDEN_WALL, Step.SWEEP_GARDEN, Step.DRIVE_TO_SPOT,
        Step.STOPPED}) {
      runTo(s, 15);
      assertTrue(seq.takeNewStep());
    }
    while (t < 29.5) { // Stays stopped: no volley, no park
      t += DT;
      seq.update(t, true, false, true, false);
      assertEquals(Step.STOPPED, seq.step());
      assertFalse(seq.shoot(t));
      assertTrue("keeps the Garden's balls in", seq.intake());
      assertFalse(seq.armDown());
    }
  }

  @Test
  public void onlyThePreloadsAreShot() {
    for (Step s : Step.values()) {
      assertEquals(s.toString(), s == Step.SHOOT_PRELOAD, s.shooting);
    }
  }

  @Test
  public void stopsOnTheSpotThePreloadsAreShotFrom() {
    for (Alliance a : Alliance.values()) {
      assertEquals(SoloSequence.nearCell(a), BeesSynergySequence.cell(a));
      assertArrayEquals(AutoField.shotSpot(a, SoloSequence.nearCell(a)), BeesSynergySequence.shotSpot(a), 1e-12);
    }
  }
}
