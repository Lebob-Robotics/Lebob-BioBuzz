package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;

/** Lebot Teleop's driver settings. Editable live from Panels. */
@Configurable
public final class DriverConstants {
  // TeleOp with 4 balls in: the intake runs backward (not while shooting) and the controller pulses the whole time
  public static boolean FULL_INTAKE_REVERSES = true;
  // The intake sits stopped this long before that reverse, to spin down first
  public static double FULL_INTAKE_REVERSE_AFTER_S = 0.5;
  private DriverConstants() {}

  // TeleOp's Driver Station: false shows the driver's few lines (shot, aim, power, problems); true every subsystem's
  // state. The tuning OpModes always show it all
  public static boolean TELEMETRY_DETAIL = false;
  // Drive power at full stick while RT or RB is held. Full: the hood, wheels and heading follow the shot's rates
  // now, so the driver doesn't have to slow down to shoot
  // Half power since 1 Dec, about 0.6 m/s: the shot's lead grows with the speed (20 deg at 0.8 m/s from 1.1 m), and at
  // full power RT on the move was ready to fire for 0.2 s of 20
  // 0.4 after the driver's tests: at 0.5 the robot still ran over 0.6 m/s for a third of the RT time, where the
  // heading was within the shot's 4 deg 45% of the time against 65-73% under 0.3 m/s
  public static double AIM_DRIVE_MAX_POWER = 0.4;
  // While aiming, the drive power moves toward the stick at this much a second (DriveControl.slewWhileAiming), about
  // 0.4 m/s^2: the ball leaves 0.3 s after the decision, by when the speed has changed 0.12 m/s at the most. On the
  // patrol test with an unsteady stick the shot was ready 41% of the time at 0.4 and 52% at 0.25. 0: the stick is the
  // power at once
  // 1.2 on 2 Dec: at 0.3 a change of direction took over a second to reach the wheels (the full reverse at the aiming
  // power, 2.7 s) and the driver could not steer a path of their own with RT held. At 1.2 the aiming power is reached
  // in a third of a second; the shot waits out the change instead (FireConstants.MAX_ACCEL_TO_FIRE_MPS2)
  public static double AIM_STICK_SLEW_PER_S = 1.2;
  // While aiming, the sticks drive no faster than the shot table has a shot for at this distance (toward, away and
  // sideways), with the shot checked at AIM_SPEED_LIMIT_MARGIN times the speed too. Off: any speed, and the shot waits
  public static boolean AIM_SPEED_LIMIT_ON = true;
  public static double AIM_SPEED_LIMIT_MARGIN = 1.2;
  // But never slower than this: backing out past the table's far end has no shot at any speed
  public static double AIM_SPEED_LIMIT_MIN_MPS = 0.25;
  // The limit's power: AIM_SPEED_LIMIT_START_POWER (what the wheels need to roll; log 194737 fits speed = 1.5 m/s per
  // power over 0.15) plus the limit's power by the top speeds, plus KP power per m/s the speed is off the limit and KI
  // per second of it
  public static double AIM_SPEED_LIMIT_START_POWER = 0.15;
  // The limit also holds where the robot will be this far ahead at its speed toward the Cell, so it slows before
  // the slow zone close to the lip instead of in it
  public static double AIM_SPEED_LIMIT_LOOKAHEAD_S = 0.3;
  public static double AIM_SPEED_LIMIT_KP = 0.5;
  public static double AIM_SPEED_LIMIT_KI = 1.5;
  // Speed at full power, for the limit: Pedro's measured top speeds (65 and 48 in/s)
  public static double DRIVE_FORWARD_MPS_AT_FULL_POWER = 1.65;
  public static double DRIVE_STRAFE_MPS_AT_FULL_POWER = 1.22;

  // INIT tells the driver to swap a battery under this at rest (it rumbles once)
  public static double SWAP_BATTERY_V = 12.3;
  // Lebot Teleop: the intake only spins while LT is held, so it isn't pushing at 5-6 A all match. B's eject still
  // runs it backward. The tuning tools too, since 1 Dec. False: always on
  public static boolean INTAKE_ONLY_ON_LT = true;
  public static double RPM_TRIM_STEP = 50; // Per D-pad press while aiming
  public static double AIM_START_RPM = 2500; // Held while aiming until the first valid shot. Middle of the table
  // The upstream indexer rollers' power while LT loads. Full since 29 Nov: at full power they once pushed the front
  // ball past the held-back feeder into the spinning wheels, but that was with the last roller running; LT now stops
  // it (LOAD_LAST_ROLLER_COASTS). 0.5 if a ball goes out while loading again
  public static double LOAD_UPSTREAM_POWER = 1.0;
  // LT loading stops the last roller (before the feeder): at 0.3 it pushed the front ball past the held-back feeder
  // into the wheels with 3 balls in. The auto stops it too while it only loads (BallPath.autoLoadCoasts) and runs it in a volley to bring the next
  // ball up. Shots run it as before
  public static boolean LOAD_LAST_ROLLER_COASTS = true;
  // RT or RB let go mid-feed keeps feeding until that feed ends, at most this long, so a ball halfway through the
  // feeder goes out and is counted. Let go between feeds, they stop at once
  public static double SHOT_RELEASE_HOLD_S = 0.25;
  // Y's wall shot: the wheels and hood for one spot, set without the Cell or the pose, for when vision or the
  // odometry is off. The spot is square on the wall in front of the Hive, shooting backward, 0.91 m from the lip:
  // where the robot stood at the end of the 1 Dec 07:51 run, with the backward table's speed and angle for it
  public static double WALL_SHOT_RPM = 3220;
  public static double WALL_SHOT_HOOD_DEG = 98.4;
  // RB's hold (and a counted shot's): pushed off the spot RB was pressed on, it drives back with RB_HOLD_MIN_POWER
  // as soon as it is past RB_HOLD_DEADBAND_M, RB_HOLD_POWER_PER_M more per metre, full power from about 11 cm, less
  // RB_HOLD_DAMPING_PER_MPS per m/s of its own speed so it doesn't run through the spot. The drive brakes while it
  // holds. At 0.4 power at most (5 Dec) a defender pushed it off the spot
  public static double RB_HOLD_DEADBAND_M = 0.01;
  public static double RB_HOLD_MIN_POWER = 0.15;
  public static double RB_HOLD_POWER_PER_M = 8.0;
  public static double RB_HOLD_DAMPING_PER_MPS = 0.8;
  public static double RB_HOLD_MAX_POWER = 1.0;
  // The touchpad's counted shot (CountedShot): one ball per click, at most this many waiting at once
  public static int COUNTED_SHOT_MAX_BALLS = 4;
  // It gives up this long after the last click or ball out: the robot is empty, or there is no shot from here
  public static double COUNTED_SHOT_TIMEOUT_S = 4.0;
  // A stick pushed past this ends it and hands the drive back: the driver means to go
  public static double COUNTED_SHOT_TAKEOVER_STICK = 0.5;
}
