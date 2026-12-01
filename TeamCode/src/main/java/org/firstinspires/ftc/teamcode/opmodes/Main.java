package org.firstinspires.ftc.teamcode.opmodes;

import com.bylazar.panels.Panels;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.field.PoseHandoff;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyConstants;
import org.psilynx.psikit.core.Logger;
import org.psilynx.psikit.ftc.FtcLogTuning;
import org.psilynx.psikit.ftc.PsiKitIterativeOpMode;
import org.psilynx.psikit.ftc.wrappers.MotorWrapper;
import org.firstinspires.ftc.teamcode.opmodes.tuning.VolleyTuning;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleySettings;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleySpotDrive;

@TeleOp(name = "Lebot Teleop", group = "Robot")
public class Main extends PsiKitIterativeOpMode {
  /**
   * Serves the live log to AdvantageScope over the network. MUST be false at
   * competition. The log file is written either way.
   */
  public static final boolean LIVE_LOGGING = false;

  /**
   * Port of the live log server. Not 5800, the PsiKit default: the Panels Limelight proxy takes
   * 5800, 5801, 5805 and 5807 on the hub, so PsiKit could not bind it. Set the same port in
   * AdvantageScope (Preferences, RLOG port).
   */
  public static final int RLOG_PORT = 5810;

  /**
   * Logs each motor's current. Adds a non-bulk hub read per motor every
   * FtcLogTuning.motorCurrentReadPeriodSec: all 8 motors in one loop, about 20 ms. Off for loop speed.
   * The shooter's stall guard still reads its own two.
   */
  public static final boolean LOG_MOTOR_CURRENT = false;

  /**
   * How often PsiKit re-reads the values the bulk read doesn't cover: each motor's power and target
   * position, and each servo's settings. Each is its own hub call, about 2-3 ms, so reading them every
   * loop made the motor logging a large part of the loop. Our code doesn't read them back, so they are
   * only for the log. At 2 s the 8 motors' 3 reads each still came to about one hub call in every loop.
   */
  public static final double NON_BULK_READ_PERIOD_S = 10.0;

  /**
   * How often PsiKit re-reads each motor's settings (direction, mode, zero power behaviour), each its own
   * hub call. Its default of 0.25 s gave 20 ms spikes in the motor logging. Our code sets them once.
   */
  public static final double MOTOR_CONFIG_READ_PERIOD_S = 30.0;

  /**
   * Allows Panels (live tuning web server). MUST be false at events: R704 D
   * bans it in matches. False stops the Panels server and socket when this
   * OpMode inits, and Panels remembers that across OpModes. Panels then stays
   * off until the "Enable/Disable Panels" OpMode is run (or this is true and
   * Panels was never disabled). To remove it for good, delete the
   * com.bylazar:fullpanels dependency and every @Configurable annotation
   * and its import.
   */
  public static final boolean PANELS_ENABLED = false;

  private Robot robot;
  private boolean wasBack;
  private VolleySettings volley; // Null in a variant that sets its own (Volley Tuning)
  private boolean wasShooting;
  private int volleySpot = -1;
  private int volleyBlendSpot = -1; // The spot blended with it; -1 for none

  @Override
  protected int getRlogPort() {
    return LIVE_LOGGING ? RLOG_PORT : 0;
  }

  @Override
  protected void onPsiKitConfigureLogging() {
    configureLogging();
  }

  /** Shared with OpModes that run the whole Robot, so their logs replay the same way. */
  public static void configureLogging() {
    Logger.recordMetadata("Robot", "BioBuzz");
    Logger.recordMetadata("Mark", "3");
    Logger.recordMetadata("LiveLogging", String.valueOf(LIVE_LOGGING));
    Logger.recordMetadata("LogMotorCurrent", String.valueOf(LOG_MOTOR_CURRENT));
    Logger.recordMetadata("PanelsEnabled", String.valueOf(PANELS_ENABLED));

    // Bulk-only mode skips the Pinpoint and the non-bulk signals (motor
    // current), and without the Pinpoint in the log its pose cannot be replayed.
    FtcLogTuning.bulkOnlyLogging = false;
    FtcLogTuning.logMotorCurrent = LOG_MOTOR_CURRENT;
    FtcLogTuning.nonBulkReadPeriodSec = NON_BULK_READ_PERIOD_S;
    MotorWrapper.Companion.setConfigRefreshPeriodSec(MOTOR_CONFIG_READ_PERIOD_S);
    MotorWrapper.Companion.setMetadataRefreshPeriodSec(10.0);
    // Our code doesn't use them, and the hood and shooter log their own state
    MotorWrapper.Companion.setLogOverCurrent(false);
    MotorWrapper.Companion.setLogBusy(false);
    // PsiKit does the one Pinpoint update per loop, before user code. Our code
    // must not call update() itself (see OdometrySubsystem).
    FtcLogTuning.pinpointLoggerCallsUpdate = true;
  }

  @Override
  protected void onPsiKitInit() {
    if (!PANELS_ENABLED) {
      Panels.INSTANCE.disable();
    }
    robot = new Robot(hardwareMap, telemetry, gamepad1);
    robot.init(true); // Nothing moves until START, so INIT is allowed between AUTO and TELEOP (G403)
    if (PoseHandoff.alliance() != null) {
      robot.setAlliance(PoseHandoff.alliance()); // The auto's; X and B still change it
    }
    // RB is a standing volley, RT the one-at-a-time shoot on the move
    robot.setVolleyMode(true);
    if (usesTunedVolley()) {
      volley = VolleySettings.load(VolleyTuning.CSV_PATH);
    }
    configureRobot(robot);
  }

  /** For a variant of this TeleOp (Volley Tuning): changes the robot once it is made. Nothing here. */
  protected void configureRobot(Robot robot) {
  }

  /**
   * False for a variant that sets the volley's settings itself; true reads Volley Tuning's results. Off while
   * VOLLEY_USE_TUNING_CSV is, so RB runs the VolleyConstants volley.
   */
  protected boolean usesTunedVolley() {
    return VolleyConstants.VOLLEY_USE_TUNING_CSV;
  }

  /** The robot, for a variant of this TeleOp; null before INIT or if it threw. */
  protected Robot robot() {
    return robot;
  }

  @Override
  protected void onPsiKitInitLoop() {
    if (robot != null) {
      pollDriverSide();
      telemetry.addData("Driving from", robot.isDriverOnFarSide() ? "FAR side of the field (Share to change)"
          : "alliance wall (Share to change)");
      if (usesAutoPose() && PoseHandoff.peek(System.nanoTime()) != null) {
        telemetry.addLine("Starts where the auto ended. Robot moved since? Press A after START");
      }
      robot.initLoop();
    }
  }

  /** In INIT, Share turns the sticks round for a driver at the far wall, as when practising from the other side. */
  private void pollDriverSide() {
    boolean back = robot.getDriver().back;
    if (back && !wasBack) {
      robot.setDriverOnFarSide(!robot.isDriverOnFarSide());
    }
    wasBack = back;
  }

  @Override
  protected void onPsiKitStart() {
    if (robot != null) {
      if (usesAutoPose()) {
        robot.startFromAuto();
      } else {
        robot.start();
      }
    }
  }

  /** Lebot Teleop itself starts from the auto's end pose; a tuning variant starts as placed. */
  protected boolean usesAutoPose() {
    return getClass() == Main.class;
  }

  @Override
  protected void onPsiKitLoop() {
    robot.addPowerTelemetry(); // First on the Driver Station, for the co-driver
    // The side is picked in INIT only: Share during the match resets the ball count (DriverPad), and a press
    // here turned the sticks round mid-match
    if (robot.isDriverOnFarSide()) {
      telemetry.addData("Driving from", "FAR side (set in INIT)");
    }
    if (volley != null) {
      applyVolleySettings();
    } else if ((usesTunedVolley() || getClass() == Main.class) && robot.isTelemetryDetail()) {
      telemetry.addData(VolleyConstants.VOLLEY_ON_RT ? "Volley (RB still, RT moving)" : "Volley (RB)",
          "constants (full feed, matched speed each ball)");
    }
    robot.periodic();
    Gamepad g = robot.getDriver();
    wasShooting = g.right_trigger > Robot.TRIGGER_PRESSED || g.right_bumper;
  }

  /** Picks the volley's settings for where the robot is, between shots only, so a volley never changes mid-burst. */
  private void applyVolleySettings() {
    if (!wasShooting) {
      boolean placed = robot.isPoseValid() && robot.getLastAim() != null;
      // A backward volley takes a tuned backward spot's settings; with none, the hooded spot's as before (its trims
      // don't apply to the backward shot)
      boolean backward = placed && robot.getLastAim().backward;
      volleySpot = backward ? volley.spotFor(robot.getPose(), robot.getAimCellX(), robot.getAimCellY(), true) : -1;
      if (volleySpot < 0) {
        volleySpot = placed ? volley.spotFor(robot.getPose(), robot.getAimCellX(), robot.getAimCellY()) : -1;
      }
      VolleySettings.apply(robot, volley.blended(robot.getPose(), robot.getAimCellX(), robot.getAimCellY(), volleySpot),
          VolleySpotDrive.isBackward(volleySpot));
      volleyBlendSpot = volley.blendSpot(robot.getPose(), robot.getAimCellX(), robot.getAimCellY(), volleySpot);
    }
    String source;
    if (volleySpot < 0) {
      source = "constants (no tuned spot, or pose not placed)";
    } else {
      boolean near = volley.isNear(robot.getPose(), robot.getAimCellX(), robot.getAimCellY(), volleySpot);
      source = "tuned spot " + VolleySpotDrive.name(volleySpot) + (!near ? ", the nearest tuned one"
          : volleyBlendSpot >= 0 ? " blended with " + VolleySpotDrive.name(volleyBlendSpot) : "");
    }
    if (robot.isTelemetryDetail()) {
      telemetry.addData("Volley (RB)", source);
    }
  }

  @Override
  protected void onPsiKitStop() {
    // robot is null if init threw (e.g. a device name missing from the config).
    if (robot != null) {
      robot.stop();
    }
  }
}
