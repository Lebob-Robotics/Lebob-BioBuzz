package org.firstinspires.ftc.teamcode.shooting.volley;

import com.bylazar.configurables.annotations.Configurable;

/**
 * Volleys: Lebot Teleop RB, RT while VOLLEY_ON_RT, and Volley Tuning. A volley is RT's aimed hooded shot fired as a
 * burst: each ball goes as soon as the wheels are back at the matched speed, instead of FireConstants' one-ball pulse,
 * pause and gap. One flywheel can't launch four balls at the same instant; the burst is limited by the wheels'
 * recovery between balls.
 *
 * <p>Balls in a burst must leave at the same wheel speed and hood. Modelled (tools/shots, collide.js), two balls 0.1 s
 * apart at matched speed stay 0.12-0.18 m apart in flight (ball 0.071 m), but a second ball 200-300 RPM slower lands
 * first and the paths cross within 0.01-0.05 m. So each ball waits for the matched band below, and the feed power sets
 * how tightly the queue follows the ball ahead. Editable live from Panels.
 */
@Configurable
public final class VolleyConstants {
  private VolleyConstants() {}

  // RPM added to the table's for a volley, with the hood steepened for it (ShotTableRpm). Boost doesn't widen the
  // scoring room: modelled at 32 cells it is 75-125 RPM either side at +0, 25 above at +150, 75 either side at +200
  // to +300. So it stays 0 unless Volley Tuning shows the burst needs the headroom
  public static double VOLLEY_BOOST_RPM = 0;
  // How much the hood follows the wheels' predicted speed off the volley target (0 = fixed hood for the burst). Within
  // the band below the steepening is under 1.5 deg, inside HOOD_TOLERANCE_DEG, and the reading lags 100-250 RPM at
  // full-power recovery, so following would chase noise and move the hood between balls
  public static double VOLLEY_HOOD_FOLLOW_GAIN = 0;
  // Matched band: each ball feeds only with the wheels' mean and their speed RPM_LOOKAHEAD_S ahead this close to
  // the volley target. Below is RT's 100: the hub's speed control sits 50-80 RPM under the target at rest, and in
  // Volley Tuning balls fed 50-100 under went in as often as balls fed on it
  public static double VOLLEY_READY_BELOW_RPM = 100;
  // The top was 75 until 1 Dec. In Volley Tuning's marked balls those that left 100-150 over the target went long 24%
  // of the time against 8% within 50, and in the driver's tests that day 5 of 17 left over 100 with the misses long
  // or bounced out
  public static double VOLLEY_READY_ABOVE_RPM = 50;
  // Launch angle added to every hooded volley ball, on top of its spot's trims: steeper is shorter. The driver's
  // tests on 1 Dec missed long or bounced out, hardly ever short, with the hood already at the standing shot's
  // centring; a volley's balls leave faster than a standing one. To be found again by Volley Tuning on the new wheels
  // 1.5 was too much: with it and the band's top at 50 the next test went half in and half short (13 balls, on a
  // battery at 11.4 V under load, the wheels a median 14-37 rpm under their target)
  public static double VOLLEY_HOOD_BIAS_DEG = 0.75;
  // Backward shots burst too, for the Hive-front wedge. Their balls dip the wheels as hooded ones do, so the
  // recovery and the double-ball check carry over, but fed above the table's speed they go long. So the band's top
  // is 25 for a backward burst; its bottom stays VOLLEY_READY_BELOW_RPM (the wheels sit 50-80 under at rest). No
  // boost and no hood trims: the backward hood follows its own table
  public static boolean VOLLEY_BACKWARD_ON = true;
  public static double VOLLEY_BACKWARD_READY_ABOVE_RPM = 25;
  // Volley Tuning's backward spots search the same trim as the hooded ones, but a backward ball's range is set by the
  // RPM (Shot Tuning searches it in 100 RPM steps to 25). Each degree of trim is this many RPM, less RPM for more
  // trim as a steeper hooded ball goes shorter: the search's 1 deg step is 50 RPM, its 0.5 resolution 25, its
  // +-4 deg limit +-200
  public static double VOLLEY_BACKWARD_RPM_PER_TRIM_DEG = 50;
  // A backward volley's trims without a confirmed backward spot, against the table Shot Tuning's standing balls set
  // on 30 Nov (BackwardShotConstants). A volley's balls don't leave as a standing ball does. Its first ball landed
  // short at the standing speed (74 short, 35 in, 11 long over B1-B4) and at B4 turned from short to long at about
  // 3430 rpm, 115 over the table there, scoring 7 of 26 against 1 of 17 below and 1 of 18 above: -2.4. Balls 2-4 leave
  // 75-90 rpm over the target, as the recovery overshoots, where a standing ball leaves 30 under. They scored 79% at
  // 0.40 m, 70% at 0.64 m and 62% at 0.74 m with targets 70, 30 and 60 rpm under this table, and 40% and less from
  // 3300 rpm up at 0.75 m: +1.0, 50 rpm under
  public static double VOLLEY_BACKWARD_FIRST_BALL_TRIM_DEG = -2.4;
  public static double VOLLEY_BACKWARD_LATER_BALL_TRIM_DEG = 1.0;
  // Launch angle added for the first ball and for balls 2-4, used only without Volley Tuning's CSV. The medians of
  // the confirmed forward spots
  public static double VOLLEY_FIRST_BALL_TRIM_DEG = -0.75;
  public static double VOLLEY_LATER_BALL_TRIM_DEG = -0.75;
  // Lebot Teleop and the scoring auto read Volley Tuning's CSV for their volley settings (VolleySettings), from its
  // confirmed spots only
  public static boolean VOLLEY_USE_TUNING_CSV = true;
  // Lebot Teleop's RT shoot on the move fires its aimed hooded shots as a volley too, with RB's feed, recovery and
  // matched band; the robot keeps moving and the aim keeps leading it. False: RT one ball at a time as before
  public static boolean VOLLEY_ON_RT = true;
  // Feeder power while a volley ball feeds. Full, as RT's shot: the ball the feeder has moves away from the next
  // one, which the indexer's last roller brings up at VOLLEY_INDEXER_SCALE of it, so the gap opens 3x as fast as
  // the queue closes it
  public static double VOLLEY_FEED_POWER = 1.0;
  // Indexer power while a ball feeds, as a share of the feeder's. Between balls the indexer stages the rest of the
  // stack at full power against its stopped last roller, so the next ball is always there. Lower shares left feed
  // pulses empty and slowed the volley. The auto already runs full
  public static double VOLLEY_INDEXER_SCALE = 1.0;
  // Shortest time from a ball seen leaving to the next feed. The wheels' matched band is the main wait
  public static double VOLLEY_MIN_GAP_S = 0.05;
  // Shortest time from one volley feed to the next. TeleOp's stack, pushed up by loading, can feed faster, and two
  // balls out 0.12 s apart went into each other in the Cell
  public static double VOLLEY_MIN_FEED_SPACING_S = 0.30;
  // The next ball of a volley starts once the wheels are back within this of the target and rising, instead of
  // inside the band: the ball's 0.26 s to the wheels then overlaps their recovery. 0 waits for the band
  public static double VOLLEY_LEAD_BELOW_RPM = 150;
  // The auto's: its last roller keeps loading between balls, so the next is already at the wheels and the lead's
  // 0.26 s isn't there. With a lead the 4th preload left too soon after the 3rd, wheels well under, and missed
  public static double AUTO_VOLLEY_LEAD_BELOW_RPM = 0;
  // As AIMED_FEED_PULSE_S and AIMED_FEED_PAUSE_S, for a volley: in the auto, or with VOLLEY_FEED_PULSES. Otherwise
  // a volley's feed runs until its ball leaves: the indexer pushes a slow ball through, where each pause stopped its
  // last roller and ran the feeder back, and the ball sat there for 4-6 s
  public static boolean VOLLEY_FEED_PULSES = false;
  // Outside the auto, a volley ball stuck this long is backed off (indexer reversed 0.15 s, see IndexerRetry) and
  // pushed again, until it moves. With beam breaks: a ball blocking the beam (a free one clears it in 0.25-0.5 s).
  // Without them: a feed with no ball leaving, by the flywheel dip
  public static boolean UNJAM_ON = true;
  // A volley's first ball is fed with the upstream rollers stopped, for at most VOLLEY_FIRST_ALONE_MAX_S. Loading
  // packs the stack against the last roller, and ball 2 followed ball 1 through 0.15-0.2 s behind it, before the
  // gate could close: uncounted, and long (30 Nov Volley Tuning: ball 2 long in 16 of 32 volleys with a ball
  // uncounted, 0 of 15 with all four counted). A first ball leaves 0.15-0.48 s after its feed starts
  public static boolean VOLLEY_FIRST_ALONE = true;
  public static double VOLLEY_FIRST_ALONE_MAX_S = 0.40;
  public static double UNJAM_AFTER_S = 1.0;
  public static double VOLLEY_FEED_PULSE_S = 0.30;
  public static double VOLLEY_FEED_PAUSE_S = 0.20;
  // Between balls of a volley the feeder runs backward, as before the first ball, so every ball starts from the
  // same place as RT's shot and none creeps into the wheels while they recover
  public static boolean VOLLEY_HOLD_BETWEEN_BALLS = true;
  // Hood within this of its target for balls after the first, without the steady wait (it isn't moving)
  public static double VOLLEY_HOOD_TOLERANCE_DEG = 1.0;
  // Recovery after each ball: open loop this far below target, speed control again within the handback. The speed
  // reading lags ~0.1 s, and full power gains ~5500 RPM/s, so the wheels run on ~500 RPM past the handback point; a
  // smaller handback overshoots and rings, and the swings read as double balls. Speed control alone recovers a
  // 300-430 RPM dip to the band in ~0.25 s; only a deeper dip gets full power, handed back 450 short
  public static boolean VOLLEY_FAST_RECOVERY = true;
  public static double VOLLEY_OPEN_LOOP_BELOW_RPM = 600;
  public static double VOLLEY_HANDBACK_RPM = 450;
  // A ball's dip deeper than this (peak before it to the trough after) is taken as two balls leaving together. A
  // single ball drops 300-430 RPM under speed control
  public static double VOLLEY_DOUBLE_DIP_RPM = 600;
}
