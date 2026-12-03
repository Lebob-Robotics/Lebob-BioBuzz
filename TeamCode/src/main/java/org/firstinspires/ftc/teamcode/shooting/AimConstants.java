package org.firstinspires.ftc.teamcode.shooting;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Where an aimed shot points: the Cell it aims at, how far ahead of the robot's motion it leads, the trims, and the
 * checks a shot must pass to exist. Editable live from Panels. Metres, seconds and radians unless the name says
 * otherwise. The hood angle and RPM of each shot are in the generated {@link ShotTable}, from tools/shots/inputs.json.
 */
@Configurable
public final class AimConstants {
  private AimConstants() {}

  // Fire command to ball leaving the shooter. The flywheels' RPM dips as late as 0.30-0.35 s after the command, and
  // the pose acted on is a loop (about 55 ms) old. Shorter, strafing shots clipped the Cell's edge on the side the
  // robot was moving toward
  public static double FEED_DELAY_S = 0.30;
  public static double FEED_DELAY_MAX_S = 0.30; // Latest a ball leaves: the heading must still be on target then
  // Time constant of the low-pass on the velocity the aim uses. The ball leaves FEED_DELAY_S after the decision, so
  // it needs the mean velocity over that time, not one loop's Pinpoint sample, whose sideways noise swung the aim
  // heading and the lock chased it. Cost: through a steady 0.4 m/s^2 sideways change the aim lags about 2.5 degrees;
  // the steady gate refuses faster changes. 0 is off
  // 0.12 until 1 Dec: on a slow straight pass the aimed heading then moved with the speed's noise and the lock swung
  // after it, within the shot's 4 deg in 58% of loops and ready to fire in 15% (three passes); at 0.30, 72% and
  // 43%. Slower still to follow a real change of speed, which FireConstants.MAX_AIM_VELOCITY_LAG_MPS waits out
  // 0.30 was then too slow for a driver's stick: on 1 Dec the aim's speed read 0.14 m/s with the robot at 0.53 and
  // was still catching up half a second on. 0.15 with the drive's power slewed while aiming
  // (DriverConstants.AIM_STICK_SLEW_PER_S), which takes the sharp changes out at their source
  public static double AIM_VELOCITY_SMOOTHING_S = 0.15;

  // RB holds the robot where it was pressed, so until it has stopped there the heading, wheels and hood go to the
  // shot from that spot standing still, and nothing fires. Aimed from the pose and speed each loop instead, the
  // targets moved the whole time the robot slowed: at Pymble on 3 Dec the heading jumped 10-14 degrees, the wheels
  // about 300 RPM and the hood 3-6 degrees some 0.5 s after the press, and the first ball left a median 1.2 s after
  // it (24 presses made above 0.3 m/s). Once stopped (both below) the aim is the pose's and speed's again for the
  // rest of the press. Those presses fed at 0.09 m/s at most, 0.09 m from the spot at most. False is as before
  public static boolean HOLD_AIMS_STOPPED = true;
  public static double HOLD_STOPPED_WITHIN_M = 0.10;
  public static double HOLD_STOPPED_BELOW_MPS = 0.15;
  // A robot that never gets there (pushed, or held off the spot) still shoots: from then it aims as before
  public static double HOLD_STOP_TIMEOUT_S = 1.5;

  // Aim at the up Cell's field position once the tags have placed the robot; the tracker's Cell before that
  public static boolean AIM_AT_FIELD_CELL = true;
  // Aim at our Cell on the robot's side of the Hive (x > 0 AUDIENCE, x < 0 SCORING), not the one the tags vote up:
  // the vote flipped during runs, and the far volleys went to the far Cell, not the near one the driver meant. Which
  // Cell is right is the driver's call. False: the voted up Cell
  public static boolean AIM_AT_FRONT_CELL = true;
  public static double FRONT_CELL_SWITCH_M = 0.15; // Past x = 0 by this much before the Cell changes sides

  public static double SIDE_MARGIN_M = 0.02; // Kept clear of each side of the opening
  public static double HOOD_STOP_MARGIN_DEG = 1.0; // Targets stay this far inside the stop
  // Above this, the ball's sideways error grows too fast. 40 keeps a shot strafing at 1.2 m/s from 0.7 m (30 needed
  // 1.0 m); a 10% error in the ball's exit speed then misses sideways by about 6 cm of the opening's 20
  public static double MAX_TURNING_DEG = 40;
  /**
   * Neighbouring table cells are only blended when their hood angles are this close. Further apart
   * they are different kinds of shot, and a blend may miss, so the nearest cell is used. tools/shots/export.js
   * checks every blend in the table scores and prints the widest spread (6 now). Below it, noise flips the
   * nearest cell and the hood target jumps by whole degrees.
   */
  public static double MAX_HOOD_DIFFERENCE_TO_BLEND_DEG = 7;

  // Added to every hooded shot from the table. 0: the model, refitted to Shot Tuning's hooded balls, fires what they
  // found without one
  public static double HOODED_RPM_OFFSET = 0;
  // Added to a standing hooded shot by its distance to the lip, between these points and 0 outside them
  // (ShootOnTheMove.hoodedStandingRpmAdd). At G5, 0.79 m, the table's 3340 rpm at 64.4 deg scored 10 of 17 on 1 Dec
  // with every miss short, where 3370 had scored 12 of 12 on 29 Nov. Not added to a volley: its spots there (4, 5 and
  // 12) were tuned on the table as it was and scored 14-17 of 20
  // 1.57 m (G9) on the new flywheels, 1 Dec: the table's shot (56.4-56.9 asked, the hood at 56.2-56.7) scored 9 of
  // 10, and the search found balls in from the hood's stop at 55.2 up to 56.4, 6 of 7. Nothing is added there: more
  // RPM to lift the short edge was not tried
  public static final double[] HOODED_STANDING_ADD_DIST_M = {0.60, 0.79, 1.00};
  public static final double[] HOODED_STANDING_ADD_RPM = {0, 30, 0};
  // Launch angle added to a standing hooded shot by its distance to the lip, the same way
  // (ShootOnTheMove.hoodedStandingHoodAdd): to the middle of where Shot Tuning's balls went in on 29 Nov - 1 Dec. The
  // table's shot scored at each of these spots, but from 1.0 m out it sat 2-3 deg from the flat edge of a 9-10 deg
  // window: at 1.01 m (G6, G7) balls went in from 55-56.6 to 65.1 deg, middles 60.9 and 60.1 against the table's 58.6
  // and 59.1; at 1.27 m (G10) from 55.5 to 65.0, middle 60.3 against 57.0. At 0.73-0.80 m (G3, G5) the table was
  // already within 1 deg of the middle. Back to 0 by 1.57 m: G8 and G9 are not re-tuned, and the older balls at G9
  // went in at the table's angle. Added to a volley too (ShooterControl.standingHoodDeg)
  public static final double[] HOODED_STANDING_HOOD_DIST_M = {0.80, 1.00, 1.27, 1.57};
  // Re-searched on the evening of 1 Dec with the flywheels fitted that day (Shot Tuning session 20261201_205426, balls
  // 37-127), to the middle of where balls went in:
  //   1.02 m (G7)  in from 59.4 to 67.9, out below 59 and short from 68.4: middle 63.6 against the table's 58.8. 4.0
  //                puts it at 62.8, as G6 on the other side is not re-searched
  //   1.25 m (G10) in from 55.1 to 65.1, short from 65.6: middle 60.1 against 57.1
  //   1.29 m (G8)  in from 56.5 to 63.5, out at 56.0 and short at 64.0: middle 60.0 against 57.0
  //   0.80 m (G5)  in from 55.4 to 67.2: the table's 63.7 is inside it and G3 beside it scores only near 63.7, so 0
  //   1.56 m (G9)  9 of 9 at the table's 56.4-56.8, not searched: 0
  // G4 (0.75 m, 53 deg off) went long at the table's 63.6 and in from 66.6 to 69.1, where G2 and G3 at the same
  // distance go in to 64.8 at most: no add by distance serves both, and it is left as it was
  // 1.0 m: 5.2 once G6 (1.03 m, the other side) was searched too: long at 62.6, in from 63.1 to 68.6 with three
  // short between 64.2 and 65.9. 64.0 went in on both sides (G6 at 63.1-64.0 four times, G7 at 63.7-64.4)
  public static final double[] HOODED_STANDING_HOOD_DEG = {0, 5.2, 3.0, 0};
  // Aim turned anticlockwise on every shot outside the tuning tools, which set their own. Where Shot Tuning's aim
  // search and SOTM Tuning's hooded spots settled, and both tuning tools fire with it. Without it TeleOp aimed ~2 deg
  // right
  public static double HOODED_HEADING_TRIM_DEG = 2.0;
}
