package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.configurables.annotations.Configurable;

/** SOTM Tuning's settings, editable live from Panels. */
@Configurable
public final class SotmTuningSettings {
  private SotmTuningSettings() {}

  // Drive power for a speed: v = SPEED_PER_POWER_MPS * (power - POWER_AT_REST), fitted to logged speeds
  public static double SPEED_PER_POWER_MPS = 1.25;
  public static double POWER_AT_REST = 0.13;
  public static double TRACK_GAIN_PER_S = 2.5; // Speed added per metre off the plan's line
  // Along the line, the plan's clock waits instead: chasing a start lag at TRACK_GAIN_PER_S surged a slow pass and
  // the steady gate never opened
  public static double TRACK_ALONG_GAIN_PER_S = 1.0; // Speed added per metre behind the plan along its line
  public static double LAG_HOLD_M = 0.15; // This far behind along the line the plan's clock stops; half as far, half rate
  public static double MAX_EXTRA_S = 3.0; // The pass stops after its length plus this, however far the clock got
  public static double TRACK_SPEED_GAIN = 0.5; // Share of the speed shortfall added
  // Share of the excess speed taken off when faster than the plan along its line. Too low and the stick never
  // reverses: the plan brakes while the robot rolls on into the fence check
  public static double TRACK_BRAKE_GAIN = 1.5;
  // Drives to the plan's speed this far ahead, so the wheels start a speed change when the plan does
  public static double TRACK_LEAD_S = 0.2;
  public static double MAX_CORRECTION_MPS = 0.3;
  public static double MIN_SPEED_MPS = 0.03; // Asked for less, the drive stops rather than creeping at the least power
  public static double ABORT_TRACK_M = 0.35; // Further than this off the plan's point now, the pass stops

  // Only the straight steady passes up to this speed are planned (SotmPath.quick): the ones a match takes, as the
  // drive is held to AIM_DRIVE_MAX_POWER while aiming. 0 for the whole plan, which is hundreds of passes
  public static double QUICK_MAX_SPEED_MPS = 0.35;

  public static double READY_MIN_S = 1.0; // Aims at the start this long at least
  public static double READY_MAX_S = 3.0;
  public static double READY_HEADING_DEG = 2.0;

  /** 0: each pass's own (steady passes keep the match's gates, mid-change passes fire without them); 1: the match's; 2: none. */
  public static int GATES = 0;
  // Passes fire moving inside the match's limit of the lip (MIN_MOVING_SHOT_LIP_M) too, unless GATES is 1, so their
  // balls show whether those shots score
  public static boolean FIRE_CLOSE_MOVING = true;
  // Set from Panels for one press of B (the next pass, or stop the one running) without the gamepad; cleared at once
  public static boolean PRESS_B = false;
  public static boolean PRESS_Y = false; // The same for Y: skip the next pass, or write the last ball down as not seen
  // After each pass it drives here and holds, so a ball can be loaded by hand. Field metres, robot centre. The
  // default is the -x, -y corner (Panels' bottom left) with about 4 in to each wall: the robot is 18 in square, so its
  // centre can't get closer than 0.23 m to the wall. Off: it stays where the pass ended
  public static boolean RELOAD_BETWEEN = false;
  // The robot's centre stays at field x above this: the audience half, where the field is clear to tune. A pass,
  // the drive to it or the reload spot that goes under it is refused, and a robot found under it stops. On 1 Dec it
  // drove to the far half twice: to the reload corner, and to a pass planned at the far Cell. -9 for the whole field
  public static double KEEP_X_ABOVE_M = 0.25;
  // Set PRESS_GOTO from Panels to drive to (GOTO_X_M, GOTO_Y_M) round the Hive and hold there: the way back to its
  // half for a robot that ended up outside it. The point itself must be inside KEEP_X_ABOVE_M
  // Passes without balls, to watch the drive and the aim: nothing is written to the CSV. On 1 Dec such passes left
  // SKIP and not-seen rows in it, which a later session would have carried on from
  public static boolean DRY_RUN = false;
  // B runs the first pass whose name contains this, done or not; empty for the plan's order
  public static String ONLY_PASS = "";
  // Set PRESS_GLIDE from Panels for a patrol: GLIDE_S seconds up and down the strip at field x GLIDE_X_M, turning
  // round at y +-GLIDE_TURN_Y_M, aiming all the way, as a driver holding RT and driving would. The stick is
  // GLIDE_POWER along y with up to GLIDE_JITTER added in a new direction every GLIDE_JITTER_S, for a thumb that
  // is never still. Nothing is fired or written; the log shows how much of it the shot was ready
  public static boolean PRESS_GLIDE = false;
  public static double GLIDE_S = 20;
  public static double GLIDE_X_M = 1.15;
  public static double GLIDE_TURN_Y_M = 0.75;
  public static double GLIDE_POWER = 0.5;
  public static double GLIDE_JITTER = 0.15;
  public static double GLIDE_JITTER_S = 0.4;
  public static boolean PRESS_GOTO = false;
  public static double GOTO_X_M = 1.25;
  public static double GOTO_Y_M = -0.60;
  public static double RELOAD_X_M = -1.50;
  public static double RELOAD_Y_M = -1.50;
}
