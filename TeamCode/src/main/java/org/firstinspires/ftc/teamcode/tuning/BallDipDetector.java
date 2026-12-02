package org.firstinspires.ftc.teamcode.tuning;

/**
 * Whether a feed carried a ball: it did once the flywheels dip {@link #DIP_RPM} below the fastest they have been
 * since the feed started, within {@link #WINDOW_S}. From the fastest, not the speed as the feed started: driving away
 * from the Cell the target climbs through the feed, and two balls that dipped the wheels 196 and 164 rpm from their
 * peak ended only about 130 and 100 under where they started, so SOTM Tuning wrote neither (2 Dec). The tuning OpModes start it with each feed and write the ball's row on BALL.
 */
public final class BallDipDetector {
  // The one-ball gate pulses the feeder again ~0.8 s after a pulse that delivered nothing; those dipped under 150 rpm
  // The flywheels fitted 1 Dec dip 165-230 per ball where the ones before dipped 300-430: at 200, Shot Tuning wrote
  // 4 of about 35 balls and its search never moved on
  private static final double DIP_RPM = 150;
  private static final double WINDOW_S = 0.6;

  /** What the feed has shown so far. */
  public enum Result { WAITING, BALL, EMPTY }

  private double startS;
  private double peakRpm;
  private double dipRpm;

  /** A feed started, or a retry pulse replaced the last: a ball dips the wheels from this speed. */
  public void start(double nowS, double rpm) {
    startS = nowS;
    peakRpm = rpm;
    dipRpm = 0;
  }

  /** This loop's flywheel speed, each loop from {@link #start} until BALL or EMPTY. */
  public Result update(double nowS, double rpm) {
    peakRpm = Math.max(peakRpm, rpm);
    dipRpm = Math.max(dipRpm, peakRpm - rpm);
    if (dipRpm >= DIP_RPM) {
      return Result.BALL;
    }
    return nowS - startS > WINDOW_S ? Result.EMPTY : Result.WAITING;
  }

  /** The furthest the wheels have dropped below their fastest since the feed started. */
  public double dipRpm() {
    return dipRpm;
  }

  public double sinceStartS(double nowS) {
    return nowS - startS;
  }
}
