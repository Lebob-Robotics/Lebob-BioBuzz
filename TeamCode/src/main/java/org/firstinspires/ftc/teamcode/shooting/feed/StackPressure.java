package org.firstinspires.ftc.teamcode.shooting.feed;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Tells when the intake is pushing a packed stack: its current holds high while loading, because the balls ahead
 * can't move. Pushed on, the stack forces the first ball past the backward-held feeder into the spinning
 * flywheels, which shoot it. Loading free, the intake draws 1.8-2.2 A, and taking a ball in reads over 4.2 A for
 * under 0.4 s.
 */
@Configurable
public class StackPressure {
  /**
   * Was off: on the old intake balls coming in read 4.2-5.1 A too, so it tripped early in loading. Back on 24 Nov:
   * the new intake stalls at 9-10 A on a single ball held at the stopped last roller, and IntakeOverloadGuard cut it
   * ("severe current", then 8 A for 0.25 s) four times in two runs. Off again 26 Nov, at the drivers' request; the stall
   * catch below is ready for when it goes back on.
   */
  public static boolean ON = false;
  public static double PACKED_AMPS = 4.2;
  public static double PACKED_S = 0.4;
  /**
   * A stall, caught before the overload guard's 8 A / 0.5 s trip: the new intake goes from 2 A free to 9-10 A within
   * 0.1 s (24 Nov 150852, 150919). Two loops over it ease the intake. Spinning up reads at most 5.7 A, a ball coming
   * in on the old intake 6.6 A.
   */
  public static double STALL_AMPS = 7.0;
  public static double STALL_S = 0.05;
  /**
   * Intake power while packed. 0.35: stalled at 0.5 the new intake would draw about 5 A, over the guard's 4 A load
   * baseline, and trip on "accumulated load" after about 13 s of LT held. At 0.35 it stalls under 4 A.
   */
  public static double PACKED_INTAKE_POWER = 0.35;
  /**
   * A new LT press clears "packed" and "full" only after LT was let go this long. Drivers tap LT rapidly, 0.1 s
   * apart, so clearing on every press brought the full push back each tap.
   */
  public static double REARM_RELEASE_S = 0.5;

  /**
   * The eased intake goes back to full once its current reads under this for {@link #FREE_S}: nothing is pushing
   * back, so the stack isn't packed. Eased against a packed stack it holds 3.5-5 A; running free at half power,
   * 1.4-1.6 A. A ball taken in reads 4.8-6.6 A for 0.4-0.5 s, which can trip "packed", and eased it then stayed at
   * half power, grinding balls in.
   */
  public static double FREE_AMPS = 2.5;
  public static double FREE_S = 0.3;

  private double highSinceS = Double.NaN;
  private double stallSinceS = Double.NaN;
  private double lowSinceS = Double.NaN;

  /** Returns true once the eased intake has run free FREE_S. running is false whenever it isn't eased and turning. */
  public boolean runningFree(double nowS, boolean running, double amps) {
    if (!running || !(amps < FREE_AMPS) || !(amps > 0)) {
      lowSinceS = Double.NaN;
      return false;
    }
    if (Double.isNaN(lowSinceS)) {
      lowSinceS = nowS;
    }
    if (nowS - lowSinceS >= FREE_S) {
      lowSinceS = Double.NaN;
      return true;
    }
    return false;
  }

  /** Returns true on the loop the stack is seen packed. watching is false whenever the intake isn't loading. */
  public boolean update(double nowS, boolean watching, double amps) {
    boolean high = watching && amps >= PACKED_AMPS; // false for NaN
    boolean stalled = watching && amps >= STALL_AMPS;
    highSinceS = high ? (Double.isNaN(highSinceS) ? nowS : highSinceS) : Double.NaN;
    stallSinceS = stalled ? (Double.isNaN(stallSinceS) ? nowS : stallSinceS) : Double.NaN;
    if ((high && nowS - highSinceS >= PACKED_S) || (stalled && nowS - stallSinceS >= STALL_S)) {
      highSinceS = Double.NaN;
      stallSinceS = Double.NaN;
      return true;
    }
    return false;
  }
}
