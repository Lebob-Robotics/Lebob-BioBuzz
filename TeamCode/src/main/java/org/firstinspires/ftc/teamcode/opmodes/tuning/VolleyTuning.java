package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.teamcode.subsystems.hood.HoodSubsystem;
import org.firstinspires.ftc.teamcode.shooting.Aim;
import org.firstinspires.ftc.teamcode.tuning.BallMark;
import org.firstinspires.ftc.teamcode.tuning.MarkKeys;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyConstants;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyCalibration;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyCalibration.Ball;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyTrial;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyAutoTuner;
import org.psilynx.psikit.core.Logger;
import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.opmodes.Main;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleySpotDrive;

/**
 * Four-ball calibration at Shot Tuning's field spots. Circle/B drives to the next unfinished spot,
 * then holds it while loading with LT. Hold RB to aim and fire up to four balls; release to abort.
 * The volley ends at four detected balls or a timeout, and all four physical balls must be marked.
 *
 * <p>Marks match Shot Tuning: X tap IN; X+D-pad miss; A BOUNCE; Y unseen/not fired. LB marks every ball
 * still unmarked IN at once.
 * Hold X+Circle and release X for a collision with another ball (Circle alone always moves/cancels).
 * All numerical settings are searched automatically; the D-pad only marks miss direction.
 * INIT Y chooses carry-on/new searches; X/B select alliance. Sticks do not drive the robot. Pressing the left
 * stick (L3) switches between the hooded spots and the backward ones (B1-B4), between volleys.
 * Searches and feed power are saved separately for every spot in a new CSV; old data is untouched.
 */
@TeleOp(name = "Volley Tuning", group = "Tuning")
public class VolleyTuning extends Main {
  public static final String CSV_PATH = "/sdcard/FIRST/VolleyTuning_v3.csv";
  public static final String CSV_HEADER = VolleyCalibration.CSV_HEADER
      + ",spot,xM,yM,detected,elapsedS,releaseReason,indexerScale,profile,trialSeconds,headingTrimDeg";
  private final MarkKeys keys = new MarkKeys();
  private final VolleySpotDrive position = new VolleySpotDrive();
  private final VolleyTrial trial = new VolleyTrial();
  private final ElapsedTime clock = new ElapsedTime();
  private final Map<Integer, VolleyAutoTuner> spots = new HashMap<>();
  private final String session = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
  private List<String> history = new ArrayList<>();
  private VolleyCalibration cal;
  private int selectedSpot;
  private boolean carryOn = true;
  /**
   * The spot it starts at: a VolleySpotDrive index (grid spots shown one higher on the Driver Station),
   * {@link #FIRST_UNTUNED} for the first unconfirmed spot in Circle's order, or -1 to resume the CSV's last spot.
   */
  public static int START_SPOT = -2;
  /**
   * The first session on the flywheels fitted 1 Dec. A spot with no row from then on has only the old flywheels'
   * search: carrying on, Volley Tuning starts that spot's search afresh, and writes a RESET row for the spot with
   * its first ball so Lebot Teleop drops the old search then too. Until a spot is shot again Teleop keeps its old
   * settings. Empty carries every spot on as saved.
   */
  public static String FRESH_FROM_SESSION = "20261201_221516";
  private final java.util.Set<Integer> freshSpots = new java.util.HashSet<>();
  static final int FIRST_UNTUNED = -2;
  private boolean backwardMode;
  static final double SKIP_MARKS_S = 2.0;
  private double blockedCircleS = Double.NEGATIVE_INFINITY;
  private boolean wasInitY, wasCircle, wasY, wasAllIn, wasL3, wasRb;
  private boolean collisionMark;
  private VolleyAutoTuner auto;
  private VolleyAutoTuner.Settings settings;
  private VolleyAutoTuner.Settings trialSettings;
  private double firstFeedS;
  private double trialSeconds;
  private double[] fedSnapshot; // rpm, target, distance, toward, sideways, hood, battery, elapsed
  private String fileError;
  private String lastMarkText = "";
  private String trialReason = "";

  @Override protected void configureRobot(Robot robot) {
    robot.setVolleyMode(true);
    robot.setHoodedOnly(true);
    robot.setButtonsReserved(true);
    robot.setSticksLocked(true);
    robot.setAlliance(Alliance.BLUE);
    robot.setDriverOnFarSide(true); // Same placement/driver convention as Shot and SOTM Tuning.
    robot.setDriveBrake(true);
    robot.setAllianceFromTags(true);
    robot.setHoldFire(true);
    // The flywheels stay spinning while LT loads and the stack stages before the first feed, as in Lebot Teleop:
    // stopped for loading and spun up from rest at RB, the volleys tuned weren't the ones the match fires
    history = readCsv();
    pickStartSpot();
  }

  private void pickStartSpot() {
    if (START_SPOT == FIRST_UNTUNED) {
      selectedSpot = firstUntunedSpot();
    } else {
      selectedSpot = startSpot(START_SPOT, history);
      backwardMode = VolleySpotDrive.isBackward(selectedSpot);
    }
    auto = tuner(selectedSpot); cal = auto.calibration();
  }

  private int firstUntunedSpot() {
    return VolleySpotDrive.firstUntuned(doneSpots(), VolleySpotDrive.order(backwardMode));
  }

  private boolean[] doneSpots() {
    boolean[] done = new boolean[VolleySpotDrive.SPOTS];
    for (int i = 0; i < done.length; i++) { done[i] = spotDone(i); }
    return done;
  }

  /** Forward spots are revisited after confirming until solid; backward ones aren't tuned that far yet. */
  private boolean spotDone(int spot) {
    return tuner(spot).finished(!VolleySpotDrive.isBackward(spot));
  }

  /** L3: the other set of spots, at its first unconfirmed one. Only between volleys, with every ball marked. */
  private void switchSpots() {
    if (trial.active() || cal.marksPending()) { lastMarkText = "Finish and mark the volley before switching"; return; }
    backwardMode = !backwardMode;
    selectedSpot = firstUntunedSpot();
    auto = tuner(selectedSpot); cal = auto.calibration();
    position.stop((backwardMode ? "BACKWARD" : "HOODED") + " spots; Circle drives to spot "
        + VolleySpotDrive.name(selectedSpot));
  }

  @Override protected boolean usesTunedVolley() { return false; } // It sets each trial's settings itself

  @Override protected void onPsiKitInitLoop() {
    boolean y = robot().getDriver().y;
    if (y && !wasInitY) { carryOn = !carryOn; }
    wasInitY = y;
    telemetry.addData("Volley Tuning", carryOn ? "CARRY ON saved spots (Y: new searches)"
        : "NEW searches (Y: carry on)");
    telemetry.addData("Controls", "Circle moves/holds; LT loads FOUR; hold RB fires; X/D-pad/A mark; L3 backward");
    super.onPsiKitInitLoop();
  }

  @Override protected void onPsiKitStart() {
    if (!carryOn) {
      history.clear(); spots.clear(); pickStartSpot();
      append(resetCsvRow(session));
    }
    wasCircle = robot().getDriver().b;
    wasY = robot().getDriver().y;
    wasL3 = robot().getDriver().left_stick_button;
    clock.reset();
    super.onPsiKitStart();
  }

  @Override protected void onPsiKitLoop() {
    Robot robot = robot();
    double now = clock.seconds();
    Gamepad g = robot.getDriver(); // Same previous-loop merged pad used by Shot/SOTM Tuning.
    readMarks(g);
    if (g.b && !wasCircle && !g.x && !keys.isMarking()) { circle(now); }
    wasCircle = g.b;
    if (g.left_stick_button && !wasL3) { switchSpots(); }
    wasL3 = g.left_stick_button;
    // On the way to a backward spot it faces the Hive: turned away the cameras saw no tags and the drive stopped
    // blind after GOTO_BLIND_S (2 Dec, B3, twice). It turns its back once it is at the spot
    VolleySpotDrive.Stage stage = position.stage();
    boolean back = backwardMode && stage != VolleySpotDrive.Stage.MOVING && stage != VolleySpotDrive.Stage.ACQUIRING;
    robot.setHoodedOnly(!back);
    robot.setBackwardOnly(back);
    FieldPose pose = robot.getPose();
    position.acquire(now, pose, robot.isPoseValid() && robot.getLastAim() != null,
        robot.getPositionFixes(), robot.getAimCellX(), robot.getAimCellY(), robot.getTagsSeenAgoS());
    position.update(now, pose, robot.getVelocity(), robot.isPoseValid(), robot.getPositionFixes());
    if (!trial.active()) {
      settings = auto.current();
      robot.setVolleyTrimsDeg(settings.firstTrim, settings.laterTrim, backwardMode);
      robot.setVolleyHeadingTrimDeg(settings.headingTrim);
      robot.setVolleyFeedPower(settings.feeder);
      robot.setVolleyIndexerPower(settings.feeder * settings.indexerScale);
      robot.setVolleyBoostRpm(settings.boostRpm);
      robot.setVolleyFastRecovery(settings.fastRecovery);
    }
    if (g.right_bumper && !wasRb && !trial.active() && cal.marksPending()) { rbWhileMarking(); }
    wasRb = g.right_bumper;
    trial.input(now, g.right_bumper, position.ready(), cal.marksPending());
    finishTrial();
    robot.setTurnOverride(position.turn());
    robot.setDriveOverride(position.drive());
    robot.setHoldPoint(position.holdPoint());
    robot.setForceAim(position.shouldAim());
    robot.setHoldFire(!trial.active()); // RT alone never starts a calibration trial.
    addTelemetry();
    super.onPsiKitLoop();
    track(now);
    Logger.recordOutput("VolleyTuning/Spot", selectedSpot);
    Logger.recordOutput("VolleyTuning/Backward", backwardMode);
    Logger.recordOutput("VolleyTuning/PositionStage", position.stage().name());
    Logger.recordOutput("VolleyTuning/PositionStatus", position.status());
    Logger.recordOutput("VolleyTuning/SearchTurn", position.turn());
    Logger.recordOutput("VolleyTuning/Circle", g.b);
    Logger.recordOutput("VolleyTuning/TrialActive", trial.active());
    Logger.recordOutput("VolleyTuning/DetectedBalls", trial.balls());
    Logger.recordOutput("VolleyTuning/MarkedBalls", cal.marked());
    Logger.recordOutput("VolleyTuning/TrialReason", trialReason);
  }

  private void circle(double now) {
    if (trial.active()) { trial.cancel(); finishTrial(); return; }
    if (position.stage() == VolleySpotDrive.Stage.ACQUIRING
        || position.stage() == VolleySpotDrive.Stage.MOVING
        || position.stage() == VolleySpotDrive.Stage.SETTLING) {
      position.stop("Move cancelled; Circle retries"); return;
    }
    if (cal.marksPending()) {
      // A second Circle skips the marking: what's left is saved unseen, so that volley doesn't count
      if (now - blockedCircleS > SKIP_MARKS_S) {
        blockedCircleS = now;
        lastMarkText = "Mark all FOUR balls before moving (Circle again: skip them as unseen)";
        return;
      }
      while (cal.marksPending()) { markBall(VolleyCalibration.UNSEEN); }
    }
    blockedCircleS = Double.NEGATIVE_INFINITY;
    int next = selectedSpot;
    if (position.ready()) {
      next = VolleySpotDrive.nextVolleySpot(selectedSpot, doneSpots(), VolleySpotDrive.order(backwardMode));
      if (next < 0) { lastMarkText = "All spots confirmed"; return; }
    }
    Robot robot = robot();
    if (position.start(next, robot.getAimCellX(), robot.getAimCellY(), now, robot.getPose(),
        robot.isPoseValid() && robot.getLastAim() != null, robot.getPositionFixes())) {
      selectedSpot = next; auto = tuner(next); cal = auto.calibration();
    }
  }

  /**
   * RB pressed with marks still owed. Every ball that was detected leaving has its mark: the rest never left, so
   * they are saved unseen and the volley starts. On 30 Nov RB did nothing 53 times, mostly after a volley of three
   * balls with three marked, until Circle twice skipped the fourth and drove to the next spot.
   */
  private void rbWhileMarking() {
    if (restNeverLeft(cal.marked(), trial.balls())) {
      int from = cal.marked() + 1;
      while (cal.marksPending()) { markBall(VolleyCalibration.UNSEEN); }
      lastMarkText = String.format(Locale.US, "Balls %d-4 never left: saved unseen", from);
    } else {
      lastMarkText = String.format(Locale.US, "RB WAITS: mark ball %d/4 first (%d left the robot)",
          cal.marked() + 1, trial.balls());
      gamepad1.rumble(200);
    }
  }

  /** The balls still unmarked were not detected leaving: {@code marked} marks made of {@code detected} balls out. */
  static boolean restNeverLeft(int marked, int detected) {
    return marked >= detected;
  }

  private void readMarks(Gamepad g) {
    collisionMark |= g.x && g.b;
    BallMark mark = keys.update(g.x, g.a, g.dpad_up, g.dpad_down, g.dpad_left, g.dpad_right);
    boolean unseen = g.y && !wasY && !g.x;
    wasY = g.y;
    boolean allIn = g.left_bumper && !wasAllIn && !g.x;
    wasAllIn = g.left_bumper;
    if (allIn && !trial.active() && cal.marksPending()) { // LB: every ball still unmarked went IN, in one press
      while (cal.marksPending()) { markBall("IN"); }
      return;
    }
    String text = mark != null ? collisionMark ? VolleyCalibration.HIT : mark.toString()
        : unseen ? VolleyCalibration.UNSEEN : null;
    if (!g.x) { collisionMark = false; }
    if (trial.active() || !cal.marksPending() || text == null) { return; }
    markBall(text);
  }

  private void markBall(String text) {
    Ball ball = cal.mark(text);
    lastMarkText = String.format(Locale.US, "spot %s volley %d ball %d/4: %s",
        VolleySpotDrive.name(selectedSpot), ball.volley, ball.index + 1, text);
    write(ball);
    if (!cal.marksPending()) {
      boolean wasDone = spotDone(selectedSpot);
      auto.completed(cal.balls(), trialSeconds, trialReason);
      cal = auto.calibration();
      if (!wasDone && spotDone(selectedSpot)) {
        lastMarkText = "SPOT " + VolleySpotDrive.name(selectedSpot) + " DONE";
        gamepad1.rumbleBlips(3); // Three blips: not the full stack's single rumble
      }
    }
  }

  private void track(double now) {
    Robot robot = robot();
    boolean feed = robot.isVolleyShot() && robot.feedStartedThisLoop();
    boolean left = robot.isVolleyShot() && robot.ballLeftThisLoop();
    boolean wasActive = trial.active();
    if (feed && wasActive) {
      Aim aim = robot.getLastAim();
      fedSnapshot = new double[] {robot.shooter.getRpm(), robot.shooter.getTargetRpm(),
          aim == null ? Double.NaN : aim.shot.distanceToLipM,
          aim == null ? Double.NaN : aim.shot.speedTowardCellMps,
          aim == null ? Double.NaN : aim.shot.sidewaysSpeedMps,
          HoodSubsystem.ticksToAngle(robot.hood.getTarget()), robot.getBatteryVolts(), now};
    }
    if (trial.observe(feed, left)) {
      trialSettings = settings;
      firstFeedS = now;
      for (Ball unseen : cal.startVolley(settings.firstTrim, settings.laterTrim)) { write(unseen); }
    }
    if (wasActive) {
      while (cal.balls().size() < trial.balls()) {
        Ball ball = cal.fed();
        if (fedSnapshot != null) {
          ball.fedRpm = fedSnapshot[0]; ball.targetRpm = fedSnapshot[1]; ball.lipM = fedSnapshot[2];
          ball.towardMps = fedSnapshot[3]; ball.sidewaysMps = fedSnapshot[4]; ball.hoodDeg = fedSnapshot[5];
          ball.batteryVolts = fedSnapshot[6]; ball.elapsedS = fedSnapshot[7];
        }
      }
      if (trial.balls() > 0 && Double.isFinite(robot.getVolleyDipDepthRpm())) {
        cal.dip(trial.balls() - 1, robot.getVolleyLeftAtRpm(), robot.getVolleyDipDepthRpm(),
            VolleyConstants.VOLLEY_DOUBLE_DIP_RPM);
      }
    }
    finishTrial();
  }

  private void finishTrial() {
    if (trial.takeFinished()) {
      cal.finishVolley();
      for (Ball b : cal.balls()) { b.headingTrimDeg = trialSettings.headingTrim; }
      trialReason = trial.reason();
      trialSeconds = Math.max(0.001, clock.seconds() - firstFeedS);
    }
  }

  @Override protected void onPsiKitStop() {
    trial.cancel(); finishTrial();
    if (cal != null) { for (Ball ball : cal.markRestUnseen()) { write(ball); } }
    Robot robot = robot();
    if (robot != null) {
      robot.setHoldFire(true); robot.setForceAim(false); robot.setHoldPoint(null);
      robot.setTurnOverride(0); robot.setDriveOverride(null); robot.setSticksLocked(false); robot.setHoodedOnly(false);
      robot.setBackwardOnly(false); robot.setVolleyTrimsDeg(Double.NaN, Double.NaN);
    }
    super.onPsiKitStop();
  }

  private VolleyAutoTuner tuner(int spot) {
    VolleyAutoTuner t = spots.get(spot);
    if (t == null) {
      t = new VolleyAutoTuner();
      if (carryOn) {
        List<String> rows = rowsForSpot(history, spot);
        if (onlyOlder(history, spot, FRESH_FROM_SESSION)) {
          freshSpots.add(spot); // Its search is from the old flywheels: started over, not replayed
        } else {
          t.replay(rows);
        }
      }
      spots.put(spot, t);
    }
    return t;
  }

  /**
   * True when the spot has rows, and none at or after the first row of session {@code from} (so none on the new
   * flywheels). False when {@code from} is empty or not in the file: then everything is carried on.
   */
  static boolean onlyOlder(List<String> lines, int spot, String from) {
    if (from == null || from.isEmpty() || lines.isEmpty()) { return false; }
    int col = column(lines.get(0), "spot");
    int ses = column(lines.get(0), "session");
    if (col < 0 || ses < 0) { return false; }
    int first = -1;
    boolean any = false;
    String name = Integer.toString(spot);
    for (int i = 1; i < lines.size(); i++) {
      String[] cells = lines.get(i).split(",", -1);
      if (cells.length <= Math.max(col, ses)) { continue; }
      if (first < 0 && from.equals(cells[ses])) { first = i; }
      if (name.equals(cells[col])) {
        if (first >= 0) { return false; }
        any = true;
      }
    }
    return first >= 0 && any;
  }

  /** A RESET row for one spot: its search starts over from here, the other spots' carry on. */
  static String resetCsvRow(String session, int spot) {
    return resetCsvRow(session).replaceFirst(",-1(,|$)", "," + spot + "$1");
  }

  static String resetCsvRow(String session) {
    String[] names = CSV_HEADER.split(",", -1);
    StringBuilder row = new StringBuilder();
    for (int i = 0; i < names.length; i++) {
      if (i > 0) { row.append(','); }
      if (names[i].equals("session")) { row.append(session); }
      else if (names[i].equals("mark")) { row.append(VolleyCalibration.RESET); }
      else if (names[i].equals("spot")) { row.append(-1); }
    }
    return row.toString();
  }

  /** A RESET row naming no spot (-1 or blank) starts every spot over; one naming a spot, only that spot. */
  static boolean resetsEverySpot(String spotCell) {
    try {
      return Integer.parseInt(spotCell.trim()) < 0;
    } catch (NumberFormatException e) {
      return true;
    }
  }

  /** Keeps independent searches per spot; a global RESET applies to all of them. */
  public static List<String> rowsForSpot(List<String> lines, int spot) {
    List<String> out = new ArrayList<>();
    if (lines.isEmpty()) { return out; }
    out.add(lines.get(0));
    int col = column(lines.get(0), "spot");
    int mark = column(lines.get(0), "mark");
    if (col < 0 || mark < 0) { return out; }
    for (String line : lines.subList(1, lines.size())) {
      String[] cells = line.split(",", -1);
      if (cells.length > Math.max(col, mark) && (Integer.toString(spot).equals(cells[col])
          || (VolleyCalibration.RESET.equals(cells[mark]) && resetsEverySpot(cells[col])))) { out.add(line); }
    }
    return out;
  }

  /**
   * rowsForSpot for spots 0 to {@code spots} - 1 at once. Loading the settings needs every spot, so each row is split
   * once rather than once per spot.
   */
  public static List<List<String>> rowsBySpot(List<String> lines, int spots) {
    List<List<String>> out = new ArrayList<>();
    for (int i = 0; i < spots; i++) {
      List<String> rows = new ArrayList<>();
      if (!lines.isEmpty()) { rows.add(lines.get(0)); }
      out.add(rows);
    }
    if (lines.isEmpty()) { return out; }
    int col = column(lines.get(0), "spot");
    int mark = column(lines.get(0), "mark");
    if (col < 0 || mark < 0) { return out; }
    String[] names = new String[spots];
    for (int i = 0; i < spots; i++) { names[i] = Integer.toString(i); }
    for (String line : lines.subList(1, lines.size())) {
      String[] cells = line.split(",", -1);
      if (cells.length <= Math.max(col, mark)) { continue; }
      boolean reset = VolleyCalibration.RESET.equals(cells[mark]) && resetsEverySpot(cells[col]);
      for (int i = 0; i < spots; i++) {
        if (reset || names[i].equals(cells[col])) { out.get(i).add(line); }
      }
    }
    return out;
  }

  static int startSpot(int configured, List<String> lines) {
    return configured >= 0 && configured < VolleySpotDrive.SPOTS ? configured : lastSpot(lines);
  }

  static int lastSpot(List<String> lines) {
    if (lines.isEmpty()) { return 0; }
    int col = column(lines.get(0), "spot");
    for (int i = lines.size() - 1; col >= 0 && i > 0; i--) {
      String[] c = lines.get(i).split(",", -1);
      if (c.length > col) {
        try {
          int spot = Integer.parseInt(c[col]);
          if (spot == -1) { return 0; }
          if (spot >= 0 && spot < VolleySpotDrive.SPOTS) { return spot; }
        } catch (NumberFormatException ignored) { }
      }
    }
    return 0;
  }

  private static int column(String header, String name) {
    String[] cols = header.split(",", -1);
    for (int i = 0; i < cols.length; i++) { if (cols[i].equals(name)) { return i; } }
    return -1;
  }

  /** The few lines that matter first: is this spot done, what to press next. The search details go below. */
  private void addTelemetry() {
    String spot = VolleySpotDrive.name(selectedSpot);
    boolean backward = VolleySpotDrive.isBackward(selectedSpot);
    if (spotDone(selectedSpot)) {
      telemetry.addLine("########  SPOT " + spot + " DONE  ########");
    } else {
      telemetry.addData("SPOT " + spot, auto.progress(!backward));
    }
    telemetry.addData("DO", nextStep());
    telemetry.addData("Last", lastMarkText);
    telemetry.addData("Position", position.status());
    if (fileError != null) { telemetry.addData("CSV", fileError); }
    telemetry.addLine("---- details ----");
    telemetry.addData("Spots", backwardMode ? "BACKWARD B1-B4 (L3: hooded)" : "HOODED (L3: backward B1-B4)");
    telemetry.addData("First ball", VolleyCalibration.describe(cal.firstSearch()));
    telemetry.addData("Balls 2-4", VolleyCalibration.describe(cal.laterSearch()));
    VolleyAutoTuner.Settings next = auto.current();
    telemetry.addData("AUTOMATIC", auto.status());
    telemetry.addData("Trial settings", "feeder %.2f; indexer %.2f; boost %.0f; recovery %s; trims %+.1f/%+.1f",
        next.feeder, next.feeder * next.indexerScale, next.boostRpm,
        next.fastRecovery ? "FULL" : "PID", next.firstTrim, next.laterTrim);
    for (Ball b : cal.balls()) {
      telemetry.addData("Ball " + (b.index + 1), "%s; fed %+.0f RPM; dip %.0f; trim %+.1f; %s",
          b.detected ? "detected" : "dip missed/not fired", b.fedRpm - b.targetRpm, b.dipRpm, b.trimDeg,
          b.mark == null ? "unmarked" : b.mark);
    }
  }

  /** The one thing to do now. */
  private String nextStep() {
    if (trial.active()) {
      return String.format(Locale.US, "Hold RB: %d/4 out. Let go to stop", trial.balls());
    }
    if (cal.marksPending()) {
      return String.format(Locale.US, "Mark ball %d/4: LB all IN | X in | X+D-pad miss | A bounce | Y unseen",
          cal.marked() + 1);
    }
    if (spotDone(selectedSpot)) {
      int next = VolleySpotDrive.nextVolleySpot(selectedSpot, doneSpots(), VolleySpotDrive.order(backwardMode));
      return next < 0 ? "ALL " + (backwardMode ? "BACKWARD" : "HOODED") + " SPOTS DONE. L3: the other set"
          : "Circle: drive to spot " + VolleySpotDrive.name(next);
    }
    if (!position.ready()) { return "Circle: drive to spot " + VolleySpotDrive.name(selectedSpot); }
    return "Load 4 with LT, then hold RB";
  }

  private void write(Ball ball) {
    double[] p = VolleySpotDrive.point(selectedSpot, robot().getAimCellX(), robot().getAimCellY());
    if (freshSpots.remove(selectedSpot)) {
      append(resetCsvRow(session, selectedSpot)); // The old flywheels' search for this spot ends here for Teleop too
    }
    append(resultRow(session, cal, ball, trialSettings, selectedSpot, p, trialSeconds, trialReason));
  }

  public static String resultRow(String session, VolleyCalibration cal, Ball ball, VolleyAutoTuner.Settings settings,
      int spot, double[] point, double trialSeconds, String reason) {
    return cal.row(session, ball, settings.boostRpm, settings.fastRecovery,
        VolleyConstants.VOLLEY_DOUBLE_DIP_RPM, ball.batteryVolts)
        + String.format(Locale.US, ",%d,%.3f,%.3f,%b,%.3f,%s,%.2f,%d,%.3f", spot, point[0], point[1],
            ball.detected, ball.elapsedS, reason, settings.indexerScale, settings.profile, trialSeconds) + String.format(Locale.US, ",%.2f", settings.headingTrim);
  }

  private List<String> readCsv() {
    List<String> lines = new ArrayList<>();
    File file = new File(CSV_PATH);
    if (!file.exists()) { return lines; }
    try (BufferedReader in = new BufferedReader(new FileReader(file))) {
      for (String line = in.readLine(); line != null; line = in.readLine()) { lines.add(line); }
    } catch (IOException e) {
      fileError = "not read: " + e.getMessage(); RobotLog.ee("VolleyTuning", e, "Can't read CSV");
    }
    return lines;
  }

  private void append(String row) {
    if (Logger.isReplay()) { return; }
    File file = new File(CSV_PATH);
    boolean empty = !file.exists() || file.length() == 0;
    try (FileWriter out = new FileWriter(file, true)) {
      if (empty) { out.write(CSV_HEADER + "\n"); }
      out.write(row + "\n");
      fileError = null;
    } catch (IOException e) {
      fileError = "not saved: " + e.getMessage(); RobotLog.ee("VolleyTuning", e, "Can't write CSV");
    }
  }
}
