package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.auto.SynergySequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.junit.Test;

public class SynergySequenceTest {
  private static final double DT = 0.02;
  private final SynergySequence seq = new SynergySequence(0);
  private double t = 0;

  /** Every drive arrives 0.5 s after its step starts; the robot is empty (so volleys end), full at the Flower. */
  private void runTo(Step target, double limitS) {
    double stepStart = t;
    Step was = seq.step();
    while (seq.step() != target) {
      t += DT;
      if (seq.step() != was) {
        was = seq.step();
        stepStart = t;
      }
      seq.update(t, t - stepStart >= 0.5, false, true, true);
      assertTrue("stuck in " + seq.step() + " before " + target + " at " + t, t < limitS);
    }
  }

  @Test
  public void waitsAtTheSpotUntilTheTagsShowOurCellUpThenRunsThePlanInOrder() {
    seq.takeNewStep();
    assertEquals(Step.DRIVE_TO_SPOT, seq.step());
    runTo(Step.WAIT_FOR_UP, 2);
    while (t < 6) { // The partner has not tipped it yet
      t += DT;
      seq.update(t, true, false, true, false);
      assertEquals(Step.WAIT_FOR_UP, seq.step());
      assertFalse(seq.shoot(t));
      assertTrue(seq.watchingHive());
    }
    assertNull(seq.sawUp());
    seq.hive(true);
    runTo(Step.SHOOT_PRELOAD, 6.1);
    assertEquals(Boolean.TRUE, seq.sawUp());
    assertFalse(seq.watchingHive());
    for (Step s : new Step[] {Step.DRIVE_TO_FLOWER, Step.LOWER_ARM, Step.INTAKE_FLOWER, Step.BACK_FROM_FLOWER,
        Step.SHOOT_FLOWER, Step.DRIVE_TO_PARK, Step.PARKED}) {
      runTo(s, SynergySequence.PARK_BY_S);
    }
  }

  @Test
  public void shootsThePreloadsAtOnceWhenOurCellIsAlreadyUpOnArriving() {
    seq.hive(true);
    runTo(Step.SHOOT_PRELOAD, 1);
    assertEquals(Boolean.TRUE, seq.sawUp());
  }

  @Test
  public void shootsThePreloadsAnywayByShootByAndStillFitsTheFlowerAndItsVolley() {
    runTo(Step.SHOOT_PRELOAD, SynergySequence.SHOOT_BY_S + 2 * DT);
    assertEquals(SynergySequence.SHOOT_BY_S, t, DT);
    assertEquals(Boolean.FALSE, seq.sawUp());
    // A slow run of it: every volley its full wait, the Flower its full time, never full
    double stepStart = t;
    Step was = seq.step();
    boolean shotFlower = false;
    while (seq.step() != Step.PARKED) {
      t += DT;
      if (seq.step() != was) {
        was = seq.step();
        stepStart = t;
      }
      shotFlower |= seq.step() == Step.SHOOT_FLOWER && seq.shoot(t);
      seq.update(t, t - stepStart >= 1.0, false, false, false);
      assertTrue("stuck in " + seq.step(), t < 30);
    }
    assertTrue("the Flower's volley was shot", shotFlower);
    assertTrue("parked by " + t, t <= SynergySequence.PARK_BY_S + 1.0 + 4 * DT); // The 1 s drive from PARK_BY_S
  }

  @Test
  public void skipsTheFlowerWhenThePreloadsEndTooLate() {
    runTo(Step.WAIT_FOR_UP, 2);
    while (t < SynergySequence.LATEST_FLOWER_S) { // Held up: say the odometry was slow to be ready
      t += DT;
    }
    runTo(Step.SHOOT_PRELOAD, t + 2 * DT);
    runTo(Step.DRIVE_TO_PARK, 30);
    runTo(Step.PARKED, 30);
  }

  @Test
  public void backsOutOfTheFlowerInTimeToParkAndParksInsteadOfShooting() {
    seq.hive(true);
    runTo(Step.INTAKE_FLOWER, 10);
    double exitBy = SynergySequence.PARK_BY_S - AutoSequence.FLOWER_EXIT_S;
    t = exitBy - DT; // In the Flower as its time runs out
    seq.update(t, false, false, false, false);
    assertEquals(Step.BACK_FROM_FLOWER, seq.step());
    assertTrue(seq.armDown());
    t = exitBy + 0.5;
    seq.update(t, true, false, false, false);
    assertEquals("no time for the volley", Step.DRIVE_TO_PARK, seq.step());
    assertFalse(seq.armDown());
    runTo(Step.PARKED, 30);
  }

  @Test
  public void parkByEndsTheVolley() {
    seq.hive(true);
    runTo(Step.SHOOT_FLOWER, 20);
    while (t < SynergySequence.PARK_BY_S + DT) {
      t += DT;
      seq.update(t, false, false, false, false); // Never arrives at the spot
    }
    assertEquals(Step.DRIVE_TO_PARK, seq.step());
  }

  @Test
  public void shootsOnlyStoppedAtTheSpotAndRunsTheIntakeForTheFlower() {
    seq.hive(true);
    assertFalse(seq.intake());
    runTo(Step.SHOOT_PRELOAD, 1);
    assertFalse("not before it has stopped", seq.shoot(t));
    assertFalse(seq.intake());
    t += DT;
    seq.update(t, true, false, false, false);
    assertTrue(seq.shoot(t));
    assertTrue("for the 4th ball", seq.intake());
    runTo(Step.DRIVE_TO_FLOWER, 10);
    assertFalse(seq.intake());
    assertFalse(seq.armDown());
    runTo(Step.LOWER_ARM, 10);
    assertTrue(seq.armDown());
    assertTrue(seq.intake());
    assertTrue(seq.isFacingStep());
    runTo(Step.SHOOT_FLOWER, 20);
    assertFalse("up on the drive back", seq.armDown());
    assertTrue(seq.intake());
    assertFalse("not on the drive", seq.shoot(t));
    runTo(Step.PARKED, 30);
    t += DT;
    seq.update(t, true, false, false, false);
    assertFalse(seq.shoot(t));
    assertFalse(seq.intake());
  }

  @Test
  public void countsFourBallsAsAVolley() {
    seq.hive(true);
    runTo(Step.SHOOT_PRELOAD, 1);
    t += DT;
    seq.update(t, true, false, false, false);
    for (int i = 0; i < AutoSequence.BALLS_PER_VOLLEY; i++) {
      assertEquals(Step.SHOOT_PRELOAD, seq.step());
      t += 0.3;
      seq.update(t, true, true, false, false);
    }
    assertEquals(Step.DRIVE_TO_FLOWER, seq.step());
    assertEquals(4, seq.ballsShot());
  }

  @Test
  public void bothVolleysGoIntoTheCellOnTheCornersSideFromItsTunedSpot() {
    assertEquals(Cell.SCORING, SynergySequence.cell(Alliance.RED));
    assertEquals(Cell.AUDIENCE, SynergySequence.cell(Alliance.BLUE));
    for (Alliance a : Alliance.values()) {
      double[] corner = AutoField.forAlliance(CornerSequence.CORNER, a);
      double[] spot = SynergySequence.shotSpot(a);
      double[] aim = AutoField.autoAimPoint(a, SynergySequence.cell(a));
      assertEquals("the Cell is on the corner's side", Math.signum(corner[0]), Math.signum(aim[0]), 0);
      assertArrayEquals(AutoField.shotSpot(a, SynergySequence.cell(a)), spot, 1e-12);
      assertEquals(Math.signum(corner[0]), Math.signum(spot[0]), 0);
      assertEquals(Math.signum(corner[1]), Math.signum(spot[1]), 0);
      double[] out = SynergySequence.spotFacingWall(a);
      assertEquals(spot[0], out[0], 1e-12);
      assertEquals(spot[1], out[1], 1e-12);
      assertEquals("faces our wall on the drive out", corner[2], out[2], 1e-12);
      double halfDiagonal = AutoField.ROBOT_HALF_M * Math.sqrt(2); // Any turn
      assertTrue(AutoField.FIELD_HALF_M - Math.abs(spot[0]) > halfDiagonal);
      assertTrue(AutoField.FIELD_HALF_M - Math.abs(spot[1]) > halfDiagonal);
      double[] flower = AutoField.forAlliance(AutoField.REAR_FLOWER, a);
      assertTrue("the Flower's stop is near the spot",
          Math.hypot(flower[0] - spot[0], flower[1] - spot[1]) < 0.6);
      assertArrayEquals(AutoField.edgePark(a), SynergySequence.parkSpot(a), 1e-12);
    }
  }
}
