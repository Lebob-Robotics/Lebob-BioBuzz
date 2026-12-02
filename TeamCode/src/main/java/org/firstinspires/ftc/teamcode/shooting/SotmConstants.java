package org.firstinspires.ftc.teamcode.shooting;

import com.bylazar.configurables.annotations.Configurable;

/** Corrections for shots taken while the robot moves. Editable live from Panels. */
@Configurable
public final class SotmConstants {
  private SotmConstants() {}

  // Moving-shot corrections, scaled for fitting them to SOTM Tuning's balls (tools/analysis/sotm_report.py). 1 is the
  // model as built: the sideways speed the shooter turns to cancel, and the speed toward the Cell the table looks up
  public static double SOTM_SIDEWAYS_GAIN = 1.0;
  public static double SOTM_TOWARD_GAIN = 1.0;
  // Share of the ground speed lost to the sideways turn that the lookup makes up for (ShootOnTheMove.calculate). 1 is
  // exact for the table's model; 0 is the old cancel-sideways-only shot, which landed 4 cm short at 0.5 m/s sideways
  // and 15-27 cm short at 1 m/s
  public static double SOTM_SIDEWAYS_RANGE_GAIN = 1.0;
  // Straight corrections per m/s of the speed the shot was looked up with, from SOTM Tuning's spot searches: launch
  // angle added for speed toward the Cell, RPM added for it, and aim turned anticlockwise for sideways speed (left +).
  // All left at 0 as within noise, and the release delay matched FEED_DELAY_S: the moving model is right as built
  // 2 Dec, the new flywheels, 0.30 m/s: at 1.23 m the spot driving across scored from +0.8 to +2.5 deg and the one
  // driving away at 0.32 m/s from -2.9 to +0.3, which no one trim serves; 4 deg per m/s with the distance trim below
  // puts the shot inside all five spots searched (the fifth, toward at 1.55 m, was not finished)
  public static double SOTM_HOOD_DEG_PER_TOWARD_MPS = 4.0;
  // Launch angle added to a moving hooded shot by its distance to the lip, in TeleOp only (the tuning tools measure
  // against the bare table). Straight between the points, held past the ends; full from MOVING_SHOT_SPEED_MPS, none at
  // rest. The found spots' hood centres run with distance, not speed, and standing balls don't show it. With it all the
  // spots' scoring windows hold the shot; without it some miss
  // 2 Dec: the spots' centres at no speed toward the Cell, with the 4 deg per m/s above taken out: -1.7 at 0.97 m
  // (in from -7.6 to +4.3), +1.2 at 1.23 m, +0.3 at 1.55 m. Before the new flywheels: -2.3 at 0.95 m, +0.7 at 1.48 m
  public static final double[] SOTM_HOOD_TRIM_DIST_M = {0.97, 1.23, 1.55};
  public static final double[] SOTM_HOOD_TRIM_DEG = {-1.7, 1.2, 0.3};
  public static double SOTM_RPM_PER_TOWARD_MPS = 0;
  public static double SOTM_HEADING_DEG_PER_SIDEWAYS_MPS = 0;
  public static double SOTM_BACKWARD_RPM_PER_TOWARD_MPS = 0;
  public static double SOTM_BACKWARD_HEADING_DEG_PER_SIDEWAYS_MPS = 0;
}
