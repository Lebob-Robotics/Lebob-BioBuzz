package org.firstinspires.ftc.teamcode.tuning;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.tuning.BallDipDetector.Result;
import org.junit.Test;

public class BallDipDetectorTest {
  @Test
  public void aBallDipsTheWheels150RpmWithinTheWindow() {
    BallDipDetector d = new BallDipDetector();
    d.start(10.0, 3500);
    assertEquals(Result.WAITING, d.update(10.1, 3400));
    assertEquals(Result.WAITING, d.update(10.2, 3351));
    assertEquals(Result.BALL, d.update(10.3, 3350));
    assertEquals(150, d.dipRpm(), 1e-9);
    assertEquals(0.3, d.sinceStartS(10.3), 1e-9);
  }

  @Test
  public void theDeepestDipCountsThoughTheWheelsRecover() {
    BallDipDetector d = new BallDipDetector();
    d.start(0, 3500);
    d.update(0.1, 3400);
    assertEquals(Result.WAITING, d.update(0.2, 3480));
    assertEquals(100, d.dipRpm(), 1e-9);
  }

  @Test
  public void aFeedWithoutABallIsEmptyOnceTheWindowHasPassed() {
    BallDipDetector d = new BallDipDetector();
    d.start(0, 3500);
    assertEquals(Result.WAITING, d.update(0.6, 3400));
    assertEquals(Result.EMPTY, d.update(0.62, 3400));
  }

  @Test
  public void aRetryPulseStartsAgainFromTheWheelsSpeedThen() {
    BallDipDetector d = new BallDipDetector();
    d.start(0, 3500);
    d.update(0.1, 3400);
    d.start(0.5, 3450);
    assertEquals(Result.WAITING, d.update(0.6, 3350));
    assertEquals(Result.BALL, d.update(0.7, 3300));
  }

  @Test
  public void aBallIsSeenWhileTheWheelsSpeedUp() {
    // 2 Dec, SOTM Tuning driving away from the Cell: fed at 3602, up to 3667, the ball took them to 3471
    BallDipDetector d = new BallDipDetector();
    d.start(47.27, 3602);
    assertEquals(Result.WAITING, d.update(47.45, 3667));
    assertEquals(Result.WAITING, d.update(47.57, 3602));
    assertEquals(Result.BALL, d.update(47.64, 3471));
    assertEquals(196, d.dipRpm(), 1e-9);
  }

  @Test
  public void wheelsOnlySpeedingUpAreAnEmptyFeed() {
    BallDipDetector d = new BallDipDetector();
    d.start(0, 3500);
    assertEquals(Result.WAITING, d.update(0.3, 3600));
    assertEquals(Result.EMPTY, d.update(0.7, 3700));
    assertEquals(0, d.dipRpm(), 1e-9);
  }
}
