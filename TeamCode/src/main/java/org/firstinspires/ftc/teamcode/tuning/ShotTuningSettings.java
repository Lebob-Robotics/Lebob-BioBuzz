package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.configurables.annotations.Configurable;
import org.firstinspires.ftc.teamcode.shooting.BackwardShotConstants;

/** Shot Tuning's search and moving-pass settings, editable live from Panels. */
@Configurable
public final class ShotTuningSettings {
  private ShotTuningSettings() {}

  // ---- Search at each spot: each marked ball moves the hood (or the RPM, where the table's hood is on a stop, and for the backward shot)
  // Set from Panels for one press of LB (front or backward shot) without the gamepad; cleared at once. The hood then
  // makes its biggest move, which times it
  public static boolean PRESS_LB = false;
  public static boolean AUTO_SEARCH = true;
  public static double SEARCH_HOOD_STEP_DEG = 2.0; // Before the range is bracketed
  public static double SEARCH_HOOD_RESOLUTION_DEG = 0.5; // Each edge is found to within this
  public static double SEARCH_RPM_STEP = 100;
  public static double SEARCH_RPM_RESOLUTION = 25;
  public static int CONFIRM_BALLS = 3; // At the middle of the range, once both edges are known
  // The backward shot searches the RPM; an angle whose short and long meet with none in steps the hood this much steeper
  public static double BACKWARD_STEEPEN_DEG = 2.0;
  public static double BACKWARD_STEEPEST_DEG = 90; // Straight up
  public static double SEARCH_MOVED_M = 0.15; // Further than this from where the search began, marks no longer feed it
  // Front spots B passes over, as "5" or "1, 5". On 1 Dec only G7, G8 and G9 are left: G5 was tuned on 29 Nov
  // (3370 rpm, launch 56.0-70.5, middle 63.3, 12/12 marked in at the middle), G10 on 1 Dec, the rest in between
  public static String SKIP_FRONT_SPOTS = "0, 1"; // G2-G10 were searched on 1 Dec on the new flywheels
  // Backward spots B passes over, listed the same way: only G4 is left
  public static String SKIP_BACK_SPOTS = "4, 5"; // G4 re-tuned on 1 Dec and G5 on 2 Dec on the new flywheels; the rest are still to do
  // Backward spots a carried-on session goes back to though their search reached CONFIRM or DONE, listed the same
  // way. G4 sat in CONFIRM on 30 Nov after 101 balls, 22 in, which carrying on counted as found, so B never
  // returned to it. Empty this once the spot is done
  public static String REDO_BACK_SPOTS = "";

  // ---- Backward spots: the cameras face away from the Cell, so the robot turns them to the Hive to move and to
  // check the spot, then turns around to shoot
  // From 0.4 m (G0) the cameras see no Hive tags at all, so a fix just before arriving counts too
  public static int SPOT_TAG_FIXES = 2; // Tag fixes after turning before it drives
  public static double LOOK_FIX_WAIT_S = 2; // Drives anyway after this; the drive stops if it sees no tags
  public static double SPOT_FIX_M = 0.04; // A fix at the spot puts it this close before it turns around
  public static double SPOT_RECENT_FIX_S = 1.0; // Or a fix this soon before arriving
  public static double LOOK_DONE_DEG = 5;
  public static double LOOK_TIMEOUT_S = 4; // To turn the cameras to the Hive
  public static double SETTLE_MAX_S = 4; // Turns around after this even without a fix
  // While the Cell or pose isn't known (as after a restart facing away), it turns in steps to find the tags,
  // stopping between them: turning, the tags are rejected as too fast
  public static double FIND_TAGS_TURN = 0.3;
  public static double FIND_TAGS_STEP_S = 0.35;
  public static double FIND_TAGS_PAUSE_S = 0.8;
  public static double FIND_TAGS_SEEN_PAUSE_S = 2.5; // Stops this long while it sees tags, for a fix
  public static double FIND_TAGS_TIMEOUT_S = 30;

  // ---- Aim trim from left and right misses
  public static boolean AUTO_TRIM = true;
  public static double TRIM_STEP_DEG = 1.0;
  public static double TRIM_MIN_STEP_DEG = 0.25;

  // ---- Moving passes (Start): drive through the spot and fire one ball as it passes
  public static double PASS_HALF_LENGTH_M = 0.35; // Start and end this far either side of the spot
  public static double PASS_STICK_HOODED = 0.5;
  // Backward shots are only taken up to BackwardShotConstants.BACKWARD_MAX_SPEED_MPS
  public static double PASS_STICK_BACKWARD = 0.25;
  public static double PASS_FIRE_LEAD_M = 0.10; // Asks for the ball this far before the spot
  public static double PASS_READY_S = 1.0; // Lines up standing at the start first
}
