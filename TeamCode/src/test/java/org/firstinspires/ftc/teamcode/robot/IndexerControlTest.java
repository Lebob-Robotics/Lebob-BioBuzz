package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.*;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem.IndexerState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeOverloadGuard;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem.IntakeState;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.shooting.feed.IndexerRetry;
import org.firstinspires.ftc.teamcode.shooting.feed.StackPressure;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyConstants;

public class IndexerControlTest {
  @Test public void ltControlsLoadingEvenWhenIntakeProtectionIsLatched() {
    IntakeOverloadGuard intakeGuard = new IntakeOverloadGuard();
    intakeGuard.update(0, true, 9);
    assertTrue(intakeGuard.update(IntakeOverloadGuard.SEVERE_SECONDS, true, 9));
    assertEquals(IndexerState.LOAD, BallPath.indexerCommand(false, false, false, 1, false, false));
    assertEquals(IndexerState.STOP, BallPath.indexerCommand(false, false, false, 0, false, false));
    assertTrue(intakeGuard.isTripped());
  }

  @Test public void automaticIntakeDoesNotRunIndexerWithoutLt() {
    assertEquals(IndexerState.STOP, BallPath.indexerCommand(false, false, false, 0, false, false));
    assertEquals(IndexerState.STOP, BallPath.indexerCommand(false, false, false, Robot.TRIGGER_PRESSED, false, false));
    assertEquals(IndexerState.LOAD, BallPath.indexerCommand(false, false, false, Robot.TRIGGER_PRESSED + 0.01, false, false));
  }

  @Test public void waitingShotStagesUpstreamWithoutFeedingLastRoller() {
    assertEquals(IndexerState.STAGE, BallPath.indexerCommand(false, true, false, 1, false, false));
    assertEquals(IndexerState.FEED, BallPath.indexerCommand(false, true, true, 0, false, false));
  }

  @Test public void ejectRemainsAvailableAndWinsOverShooting() {
    assertEquals(IndexerState.EJECT, BallPath.indexerCommand(true, true, false, 1, false, false));
    assertEquals(IndexerState.EJECT, BallPath.indexerCommand(true, false, false, 0, false, false));
  }
  @Test public void ltCanLoadWhileScriptedAimInhibitsFire() {
    assertEquals(IndexerState.LOAD, BallPath.indexerCommand(false, true, false, 1, true, false));
    assertEquals(IndexerState.STOP, BallPath.indexerCommand(false, true, false, 0, true, false));
    assertEquals(IndexerState.STAGE, BallPath.indexerCommand(false, true, false, 1, false, false));
    assertEquals(IndexerState.FEED, BallPath.indexerCommand(false, true, true, 1, false, false));
    assertEquals(IndexerState.EJECT, BallPath.indexerCommand(true, true, false, 1, true, false));
  }

  @Test public void fullCapacityStopsLoadingButAllowsShootingAndEject() {
    assertEquals(IndexerState.STOP, BallPath.indexerCommand(false, false, false, 1, true, true));
    assertEquals(IndexerState.FEED, BallPath.indexerCommand(false, true, true, 0, false, true));
    assertEquals(IndexerState.EJECT, BallPath.indexerCommand(true, false, false, 1, false, true));
  }

  @Test public void volleyRecoveryAdvancesTheUpstreamQueueWithoutLt() {
    assertEquals(IndexerState.STAGE, BallPath.indexerCommand(false, true, false, 0, false, false));
    assertEquals(IndexerState.STOP, BallPath.indexerCommand(false, true, false, 0, true, false));
    assertEquals(IndexerState.STOP, BallPath.indexerCommand(false, false, false, 0, false, false));
  }


  @Test public void ltLoadingEasesTheUpstreamRollers() {
    double eased = DriverConstants.LOAD_UPSTREAM_POWER;
    assertEquals(eased, BallPath.loadingIndexerPower(IndexerState.LOAD, true, false, 1.0), 1e-9);
    assertEquals(eased, BallPath.loadingIndexerPower(IndexerState.STAGE, true, false, 1.0), 1e-9); // Packed
    assertEquals(1.0, BallPath.loadingIndexerPower(IndexerState.LOAD, true, true, 1.0), 1e-9); // Auto
    assertEquals(1.0, BallPath.loadingIndexerPower(IndexerState.STAGE, false, false, 1.0), 1e-9); // Shot staging
    assertEquals(1.0, BallPath.loadingIndexerPower(IndexerState.EJECT, true, false, 1.0), 1e-9);
  }

  @Test public void loadingStatesAreLoadAndStage() {
    assertTrue(BallPath.loadsBalls(IndexerState.LOAD));
    assertTrue(BallPath.loadsBalls(IndexerState.STAGE));
    assertFalse(BallPath.loadsBalls(IndexerState.FEED));
    assertFalse(BallPath.loadsBalls(IndexerState.STOP));
  }

  @Test public void packedStackLoadsWithTheLastRollerStopped() {
    assertEquals(IndexerState.STAGE, BallPath.packedLoad(IndexerState.LOAD, true));
    assertEquals(IndexerState.LOAD, BallPath.packedLoad(IndexerState.LOAD, false));
    assertEquals(IndexerState.FEED, BallPath.packedLoad(IndexerState.FEED, true)); // Shots and eject unchanged
    assertEquals(IndexerState.EJECT, BallPath.packedLoad(IndexerState.EJECT, true));
  }

  @Test public void holdingLtWhileFullRumblesInPulses() {
    assertEquals(0, DriverPad.fullRumbleMs(false, true, 5, Double.NaN));
    assertEquals(0, DriverPad.fullRumbleMs(true, false, 5, Double.NaN));
    assertEquals(DriverPad.FULL_RUMBLE_MS, DriverPad.fullRumbleMs(true, true, 5, Double.NaN));
    assertEquals(0, DriverPad.fullRumbleMs(true, true, 5.2, 5));
    assertEquals(DriverPad.FULL_RUMBLE_MS, DriverPad.fullRumbleMs(true, true, 5 + DriverPad.FULL_RUMBLE_EVERY_S, 5));
  }

  @Test public void trippedIntakeRumblesUntilReset() {
    assertEquals(0, DriverPad.intakeLockRumbleMs(false, 5, Double.NaN));
    assertEquals(DriverPad.INTAKE_LOCK_RUMBLE_MS, DriverPad.intakeLockRumbleMs(true, 5, Double.NaN)); // Trips
    assertEquals(0, DriverPad.intakeLockRumbleMs(true, 6, 5));
    assertEquals(DriverPad.INTAKE_LOCK_REMIND_MS, DriverPad.intakeLockRumbleMs(true, 5 + DriverPad.INTAKE_LOCK_REMIND_S, 5));
    assertEquals(0, DriverPad.intakeLockRumbleMs(false, 9, 5)); // LB reset it
  }

  @Test public void tappingLtKeepsAPackedStackEased() {
    double rearm = StackPressure.REARM_RELEASE_S;
    assertFalse("A 0.1 s tap", BallPath.loadingLatchesClear(true, 0.1, false, false, false));
    assertTrue("A real let-go", BallPath.loadingLatchesClear(true, rearm, false, false, false));
    assertFalse("Not with the wheels spinning: the stack would be pushed into them",
        BallPath.loadingLatchesClear(true, rearm + 5, false, false, true));
    assertFalse("Still held", BallPath.loadingLatchesClear(false, 5, false, false, false));
    assertTrue("B", BallPath.loadingLatchesClear(false, 0, true, false, true));
    assertTrue("A ball out", BallPath.loadingLatchesClear(false, 0, false, true, true));
  }

  @Test public void theWedgeForcesBackwardOnlyWhereTheBackwardTableWasShot() {
    assertTrue("230333's 0.90 m volley", AimSelector.wedgeForcesBackward(true, 0.90));
    assertTrue(AimSelector.wedgeForcesBackward(true, 0.41));
    assertFalse("against the rear wall, 1.05 m: as before", AimSelector.wedgeForcesBackward(true, 1.05));
    assertFalse(AimSelector.wedgeForcesBackward(true, Double.NaN));
    assertFalse(AimSelector.wedgeForcesBackward(false, 0.60));
  }

  @Test public void theIntakesEaseEndsOnARealLtPressEvenWithTheWheelsSpinning() {
    double rearm = StackPressure.REARM_RELEASE_S;
    assertTrue("A real let-go", BallPath.intakeEaseClears(true, rearm, false));
    assertFalse("A 0.1 s tap", BallPath.intakeEaseClears(true, 0.1, false));
    assertFalse("Still held, pushing", BallPath.intakeEaseClears(false, 5, false));
    assertTrue("Running free", BallPath.intakeEaseClears(false, 0, true));
  }

  @Test public void aFullStackStopsTheIntakeInsteadOfEjecting() {
    assertEquals(IntakeState.STOP, BallPath.intakeCommand(true, false, true));
    assertEquals(IntakeState.STOP, BallPath.intakeCommand(true, false, false));
    assertEquals(IntakeState.EJECT, BallPath.intakeCommand(true, true, true)); // B still ejects
    assertEquals(IntakeState.INTAKE, BallPath.intakeCommand(false, false, true));
    assertEquals("TeleOp's full stack pushes a 5th ball away", IntakeState.EJECT,
        BallPath.intakeCommand(true, false, false, true));
    assertEquals(IntakeState.INTAKE, BallPath.intakeCommand(false, false, true, true));
    assertFalse("Stopped first, to spin down", BallPath.reverseAllowed(0.2));
    assertTrue(BallPath.reverseAllowed(0.5));
  }

  @Test
  public void theAutoKeepsBringingBallsToTheFeederBetweenShots() {
    assertEquals(IndexerState.LOAD, BallPath.autoStage(IndexerState.STAGE, true));
    assertEquals(IndexerState.FEED, BallPath.autoStage(IndexerState.FEED, true));
    assertEquals(IndexerState.STOP, BallPath.autoStage(IndexerState.STOP, true));
    assertEquals("TeleOp stages as before", IndexerState.STAGE, BallPath.autoStage(IndexerState.STAGE, false));
  }

  @Test
  public void aVolleysFirstBallIsFedAlone() {
    assertEquals(IndexerState.FEED_ALONE, BallPath.firstBallAlone(IndexerState.FEED, true, 0.0));
    assertEquals(IndexerState.FEED_ALONE, BallPath.firstBallAlone(IndexerState.FEED, true, 0.39));
    assertEquals("A first ball that needs the push gets it", IndexerState.FEED,
        BallPath.firstBallAlone(IndexerState.FEED, true, 0.40));
    assertEquals("Later balls feed as before", IndexerState.FEED, BallPath.firstBallAlone(IndexerState.FEED, false, 0.0));
    assertEquals(IndexerState.STAGE, BallPath.firstBallAlone(IndexerState.STAGE, true, 0.0));
    assertEquals(IndexerState.EJECT, BallPath.firstBallAlone(IndexerState.EJECT, true, 0.0));
  }

  @Test
  public void agitationPausesOnlyLoading() {
    assertEquals(IndexerState.STOP, BallPath.agitated(IndexerState.LOAD, true));
    assertEquals(IndexerState.LOAD, BallPath.agitated(IndexerState.LOAD, false));
    assertEquals(IndexerState.FEED, BallPath.agitated(IndexerState.FEED, true));
    assertEquals(IndexerState.EJECT, BallPath.agitated(IndexerState.EJECT, true));
    assertEquals("the jiggle backs the stack off", IndexerState.EJECT, BallPath.agitated(IndexerState.LOAD, true, true));
    assertEquals(IndexerState.LOAD, BallPath.agitated(IndexerState.LOAD, false, true));
    assertEquals(IndexerState.FEED, BallPath.agitated(IndexerState.FEED, true, true));
    assertEquals(IndexerState.STOP, BallPath.agitated(IndexerState.STOP, true, true));
  }

  @Test public void withoutBeamsAFeedThatSendsNothingIsUnjammed() {
    // 29 Nov Volley Tuning, beams off: balls 3-4 sat 1.8-2.4 s feeding with nothing leaving, and no unjam ran
    IndexerRetry unjam = new IndexerRetry(VolleyConstants.UNJAM_AFTER_S);
    double t = 0;
    for (; t < 0.9; t += 0.02) { // Balls leaving every 0.3 s keep restarting the clock
      boolean left = Math.abs(t % 0.3) < 0.01;
      unjam.update(t, BallPath.volleyBallStuck(false, false, true), BallPath.unjamRestarts(false, left));
      assertFalse(unjam.paused());
    }
    double lastBall = 0.9;
    boolean reversed = false;
    for (; t < lastBall + VolleyConstants.UNJAM_AFTER_S + 0.05; t += 0.02) { // Then nothing goes
      unjam.update(t, BallPath.volleyBallStuck(false, false, true), BallPath.unjamRestarts(false, false));
      reversed |= unjam.paused();
    }
    assertTrue("a feed sending nothing for UNJAM_AFTER_S backs the stack off", reversed);
  }

  @Test public void withBeamsTheUnjamStillWaitsOnTheBeam() {
    assertTrue(BallPath.volleyBallStuck(true, true, false));
    assertFalse("feeding alone isn't stuck while the beam sees the ball move", BallPath.volleyBallStuck(true, false, true));
    assertFalse("the beam, not a ball leaving, restarts it", BallPath.unjamRestarts(true, true));
    assertTrue(BallPath.unjamRestarts(false, true));
    assertFalse("not feeding (recovering between balls) is never stuck", BallPath.volleyBallStuck(false, false, false));
  }

  @Test
  public void theAutoStopsTheLastRollerWhileItOnlyLoads() {
    // 30 Nov 13:09: loading on the drive from our wall's Flower pushed two balls into the wheels at 19.6 and 20.7 s
    assertTrue(BallPath.autoLoadCoasts(true, false));
    assertEquals(IndexerState.STAGE, BallPath.packedLoad(IndexerState.LOAD, BallPath.autoLoadCoasts(true, false)));
    // A volley still brings its next ball up with the last roller
    assertFalse(BallPath.autoLoadCoasts(true, true));
    assertFalse("TeleOp's LT is LOAD_LAST_ROLLER_COASTS's own", BallPath.autoLoadCoasts(false, false));
  }
}
