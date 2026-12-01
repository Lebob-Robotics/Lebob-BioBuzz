package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.shooting.feed.EmptyFeed;
import org.firstinspires.ftc.teamcode.shooting.feed.FeedShots;
import org.firstinspires.ftc.teamcode.shooting.feed.FourthBall;
import org.firstinspires.ftc.teamcode.shooting.feed.IndexerRetry;
import org.firstinspires.ftc.teamcode.shooting.feed.StackPressure;
import org.firstinspires.ftc.teamcode.shooting.feed.WheelContact;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyConstants;
import org.firstinspires.ftc.teamcode.subsystems.FeederSubsystem.FeederState;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem.IndexerState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ShooterState;
import org.psilynx.psikit.core.Logger;

/** The Robot's intake, indexer and feeder decisions each loop, from the shot, LT, B and how full the stack is. */
final class BallPath {
  private final Robot robot;

  private final IndexerRetry indexerRetry = new IndexerRetry();
  private double intakeForwardS = Double.NEGATIVE_INFINITY; // When the intake last ran forward
  private double firstFeedAtS = Double.NaN; // When this volley's first feed started; NaN outside one
  private final IndexerRetry beamUnjam = new IndexerRetry(VolleyConstants.UNJAM_AFTER_S);
  boolean intakeOn = true;
  private boolean wasFull = false;
  private final FourthBall fourthBall = new FourthBall();
  private final FeedShots feedShots = new FeedShots();
  private final EmptyFeed emptyFeed = new EmptyFeed();
  private final WheelContact wheelContact = new WheelContact();
  private boolean wheelContactFull = false; // A loading ball touched the wheels: the stack is full
  private final StackPressure stackPressure = new StackPressure();
  private boolean stackPacked = false; // The intake pushed a packed stack: it eases off and the last roller stops
  private boolean intakeEased = false; // The intake at PACKED_INTAKE_POWER; clears sooner than stackPacked
  private boolean wasLtPressed = false;
  private double ltReleasedAtS = Double.NEGATIVE_INFINITY;

  BallPath(Robot robot) {
    this.robot = robot;
  }

  /** Share: the driver says the robot is empty, so LT loads again. */
  void resetBallCount() {
    fourthBall.reset();
    wheelContactFull = false;
  }

  int ballCount() { return fourthBall.count(); }

  /** True while the stack is full: a 4th ball in the beam, or a loading ball touched the wheels. */
  boolean stackFull() { return wasFull; }

  /**
   * Intake collects while LT is held (always, with INTAKE_ONLY_ON_LT off) and reverses at full capacity. An aimed
   * shot holds the feeder backward and stops the last roller until READY. LT advances that roller gently against
   * the held feeder until a loading ball touches the spinning flywheels (WheelContact), the sign of a full stack.
   * Between shot feeds, the upstream stage keeps the second/third balls moving toward the stopped last roller.
   */
  void update(boolean aiming, boolean ready) {
    FireControl fire = robot.fireControl;
    boolean shooting = aiming || (robot.driver.y && robot.buttonsFree());
    boolean fireRequested = robot.shotRequested();
    boolean shotAllowed = fireRequested && !robot.holdFire;
    boolean enabledShot = shotAllowed && !fire.loadingShooter.blocksSpin();
    boolean ejecting = robot.driver.b && robot.buttonsFree();
    double feederPower = robot.volleyMode && fire.volleyShot && enabledShot ? robot.volleyFeedPower() : 1.0;
    double loadTrigger = Robot.loadTrigger(robot.driver.left_trigger, robot.autoIntake);
    boolean ltPressed = loadTrigger > Robot.TRIGGER_PRESSED;
    boolean loading = ltPressed && !shotAllowed;
    // Full until a ball leaves, B ejects or LT is pressed again after a real let-go (the way out if a bump looked
    // like a touch). A tap doesn't count, or tapping LT pushed the packed stack at full power on every press
    double nowS = robot.clock.seconds();
    boolean wheelsSpinning = Math.abs(robot.shooter.getMaxMeasuredRpm()) > WHEELS_STOPPED_RPM;
    if (loadingLatchesClear(ltPressed && !wasLtPressed, nowS - ltReleasedAtS, ejecting, fire.feedGate.ballLeft(),
        wheelsSpinning)) {
      wheelContactFull = false;
      stackPacked = false;
      intakeEased = false;
    }
    // The intake's ease clears on a real LT re-press even with the wheels spinning: the last roller stays stopped
    // (stackPacked) until a ball leaves, so the front ball still can't creep into the wheels
    if (intakeEaseClears(ltPressed && !wasLtPressed, nowS - ltReleasedAtS,
        stackPressure.runningFree(nowS, intakeEased && robot.intake.getIntakeState() == IntakeState.INTAKE,
            robot.intake.getAmps()))) {
      intakeEased = false;
    }
    if (!ltPressed && wasLtPressed) {
      ltReleasedAtS = nowS;
    }
    wasLtPressed = ltPressed;
    boolean watchingWheels = loading && !wheelContactFull && !robot.tuningMode
        && loadsBalls(robot.indexer.getIndexerState()) && robot.shooter.getShooterState() == ShooterState.AIM;
    boolean wheelTouch = wheelContact.update(robot.clock.seconds(), watchingWheels, robot.shooter.getRpm(),
        robot.shooter.getTargetRpm());
    // With the beams counting, a loading ball touching the wheels was shot out, not a full stack (19 Nov 173131:
    // latched full at 3 balls, LT stayed blocked). Without them the touch is still the only sign of full
    boolean beams = robot.intake.beamsConfigured() > 0;
    if (wheelTouch && !beams) {
      wheelContactFull = true;
    }
    Logger.recordOutput("Intake/WheelContactFull", wheelContactFull);
    // Not in the auto, whose intake pushes into the Flower's balls the whole time and has no LT to start over.
    // Still packed (last roller stopped), a full intake pushing hard again eases again. STAGE too: with
    // LOAD_LAST_ROLLER_COASTS, TeleOp's LT loading runs STAGE, never LOAD, and the intake was never watched
    boolean watchingIntake = StackPressure.ON && loading && !intakeEased && !robot.autoIntake && !robot.tuningMode
        && (loadsBalls(robot.indexer.getIndexerState()) || stackPacked)
        && robot.intake.getIntakeState() == IntakeState.INTAKE;
    if (stackPressure.update(robot.clock.seconds(), watchingIntake, robot.intake.getAmps())) {
      stackPacked = true;
      intakeEased = true;
    }
    Logger.recordOutput("Intake/StackPacked", stackPacked);
    Logger.recordOutput("Intake/Eased", intakeEased);
    robot.intake.setIntakePower(intakeEased ? StackPressure.PACKED_INTAKE_POWER : 1.0);
    boolean shot = feedShots.update(nowS, fire.feedGate.feedStarted(), fire.feedGate.ballLeft(),
        "FEEDING".equals(fire.feedGate.stateName()), robot.shooter.getRpm(), robot.shooter.getTargetRpm());
    Logger.recordOutput("Intake/BallShot", shot);
    boolean fourBalls = fourthBall.update(nowS, robot.intake.isBeamBlocked(), shot || (wheelTouch && beams), ejecting,
        loading && loadsBalls(robot.indexer.getIndexerState()));
    // The feed ran on with the button held and nothing left: the robot is empty, so a count left over is wrong
    boolean ranEmpty = emptyFeed.update(nowS, fireRequested, "FEEDING".equals(fire.feedGate.stateName()),
        fire.feedGate.ballLeft());
    if (ranEmpty && fourthBall.count() > 0) {
      fourthBall.reset();
      fourBalls = false;
    }
    Logger.recordOutput("Intake/RanEmpty", ranEmpty);
    Logger.recordOutput("Intake/BeamBlocked", robot.intake.isBeamBlocked());
    Logger.recordOutput("Intake/FourBalls", fourBalls);
    Logger.recordOutput("Intake/BeamBlockedLoadingS", fourthBall.blockedLoadingS());
    Logger.recordOutput("Intake/BallCount", fourthBall.count());
    boolean full = fourBalls || wheelContactFull;
    Logger.recordOutput("Intake/Full", full);
    if (full && !wasFull) {
      robot.physicalDriver.rumble(300);
    }
    wasFull = full;

    // The tuning modes too: theirs ran the whole time, pushing at the stack between shots
    boolean intakeWanted = !DriverConstants.INTAKE_ONLY_ON_LT || loadTrigger > Robot.TRIGGER_PRESSED;
    intakeOn = intakeWanted;
    boolean fullNow = full || fourthBall.fourCounted();
    // TeleOp, full and not shooting: the intake runs backward, so a 5th ball is pushed away
    if (robot.intake.getIntakeState() == IntakeState.INTAKE) { intakeForwardS = nowS; }
    boolean rejecting = DriverConstants.FULL_INTAKE_REVERSES && fullNow && !robot.autonomous && !robot.tuningMode
        && !fireRequested && reverseAllowed(nowS - intakeForwardS);
    robot.intake.setIntakeState(intakeCommand(fullNow, ejecting, intakeWanted, rejecting));
    // Y's wall shot waits for its gate too: it used to feed at once, at whatever speed the wheels had
    boolean feeding = enabledShot && (!aiming && !robot.shooterControl.wallShot || ready);
    // Full power, a volley's feed too: its indexer share (0.75) left balls sitting 3-6 s with the feed running
    // (19 Nov Volley Tuning), as the auto's slowed last roller brought the next ball up too little
    double indexerPower = 1.0;
    IndexerState indexerCommand = indexerCommand(ejecting, fireRequested, feeding, loadTrigger,
        robot.holdFire || fire.loadingShooter.blocksSpin(), full);
    indexerCommand = packedLoad(indexerCommand, stackPacked || (!robot.autonomous && DriverConstants.LOAD_LAST_ROLLER_COASTS));
    indexerCommand = autoStage(indexerCommand, robot.autonomous && fire.feedGate.feedStarts() > 0);
    indexerCommand = agitated(indexerCommand, robot.autonomous && robot.autoIndexerPaused, robot.autoIndexerReverse);
    indexerCommand = packedLoad(indexerCommand, autoLoadCoasts(robot.autonomous, fireRequested));
    if (!ejecting && (fire.loadingShooter.clearing() || (loading && !fire.loadingShooter.canLoad())
        || (robot.spinOnlyOnFire && enabledShot && !feeding && fire.feedGate.feedStarts() == 0))) {
      indexerCommand = IndexerState.STOP;
    }
    boolean firstBallPending = fire.volleyShot && enabledShot && fire.volleyFeedGate.ballsLeft() == 0;
    if (!firstBallPending) {
      firstFeedAtS = Double.NaN;
    } else if (indexerCommand == IndexerState.FEED && Double.isNaN(firstFeedAtS)) {
      firstFeedAtS = robot.clock.seconds();
    }
    indexerCommand = firstBallAlone(indexerCommand, firstBallPending, robot.clock.seconds() - firstFeedAtS);
    // Retry only after a volley has actually started. All release, clearance and shot gates still apply. Only in the
    // auto, where it backs a stuck ball off: the indexer's motors push the stack through on their own, and in
    // TeleOp and Volley Tuning its stop every 1.5 s only held the stack up
    boolean retryAllowed = robot.autonomous && fire.volleyShot && enabledShot && !ejecting
        && fire.feedGate.feedStarts() > 0
        && (indexerCommand == IndexerState.STAGE || indexerCommand == IndexerState.FEED
            || indexerCommand == IndexerState.LOAD);
    indexerRetry.update(robot.clock.seconds(), retryAllowed, fire.feedGate.ballLeft());
    // Outside the auto, a volley ball that doesn't go past UNJAM_AFTER_S is wedged on the early rollers (19 Nov
    // Volley Tuning: normally 0.25-0.5 s, but 6.5 and 11.3 s at full power until pushed by hand)
    boolean unjamAllowed = !robot.autonomous && VolleyConstants.UNJAM_ON && fire.volleyShot && enabledShot && !ejecting
        && fire.feedGate.feedStarts() > 0
        // The reverse can clear the beam or end the feed: the pause still runs out
        && (volleyBallStuck(beams, robot.intake.isBeamBlocked(), "FEEDING".equals(fire.feedGate.stateName()))
            || beamUnjam.paused())
        && (indexerCommand == IndexerState.STAGE || indexerCommand == IndexerState.FEED);
    beamUnjam.update(robot.clock.seconds(), unjamAllowed, unjamRestarts(beams, fire.feedGate.ballLeft()));
    Logger.recordOutput("Indexer/Unjam/Paused", beamUnjam.paused());
    // The pause: a short reverse, to back a stuck ball off before full power forward
    if (indexerRetry.paused() || beamUnjam.paused()) {
      indexerCommand = robot.autonomous || beamUnjam.paused() ? IndexerState.EJECT : IndexerState.STOP;
    }
    if (indexerRetry.fullPower()) { indexerPower = 1.0; }
    indexerPower = loadingIndexerPower(indexerCommand, loading, robot.autonomous, indexerPower);
    robot.indexer.setIndexerState(indexerCommand, indexerPower);
    Logger.recordOutput("Indexer/Retry/Paused", indexerRetry.paused());
    Logger.recordOutput("Indexer/Retry/FullPower", indexerRetry.fullPower());
    if (robot.spinOnlyOnFire && loading && !fire.loadingShooter.canLoad()) {
      robot.telemetry.addLine("LT: waiting for flywheels to stop");
    }
    boolean volleyBetweenBalls = fire.volleyShot && fire.volleyFeedGate.ballsLeft() > 0
        && !VolleyConstants.VOLLEY_HOLD_BETWEEN_BALLS;
    FeederState feederCommand = feederCommand(ejecting, loading || fire.loadingShooter.clearing(), shooting, feeding,
        fireRequested, fire.feedGate.feederEmpty(), volleyBetweenBalls);
    if (indexerRetry.paused() || beamUnjam.paused()) { feederCommand = FeederState.STOP; }
    robot.feeder.setFeederState(feederCommand, feederPower);
  }

  /**
   * The feeder's command. Held back whenever nothing shoots, as Volley Tuning's always-aimed robot does: stopped,
   * the spinning wheels and the intake's push took balls out of the stack between shots in Lebot Teleop, and the
   * auto, aiming all the time, left it stopped after an empty volley while the indexer staged the next pickup at
   * full power: balls went out on the way to the Flower.
   */
  static FeederState feederCommand(boolean ejecting, boolean loadingOrClearing, boolean shooting, boolean feeding,
      boolean fireRequested, boolean feederEmpty, boolean volleyBetweenBalls) {
    if (ejecting) {
      return FeederState.EJECT;
    }
    if (loadingOrClearing) {
      return FeederState.HOLD; // Even if the last trial's feed gate says empty
    }
    if (shooting && feeding) {
      return FeederState.FEED;
    }
    if (shooting && fireRequested && (feederEmpty || volleyBetweenBalls)) {
      // Between a volley's balls the feeder stops, so the next ball isn't pulled back from the wheels
      return FeederState.STOP;
    }
    return FeederState.HOLD; // The last roller isolates the moving upstream queue while an aimed shot waits
  }

  /**
   * What counts toward the volley unjam's UNJAM_AFTER_S. With beam breaks, a ball sitting in the beam. Without them
   * (taken off 29 Nov, when balls 3-4 stalled 2 s at a time with the unjam never running), feeding: the clock
   * restarts on every ball that leaves (see unjamRestarts), so it runs out only when a feed sends nothing.
   */
  static boolean volleyBallStuck(boolean beams, boolean beamBlocked, boolean feeding) {
    return beams ? beamBlocked : feeding;
  }

  /** Whether a ball leaving restarts the unjam's clock: without beams it is the only sign the feed isn't stuck. */
  static boolean unjamRestarts(boolean beams, boolean ballLeft) {
    return !beams && ballLeft;
  }

  /** Below this the flywheels count as stopped: a ball pushed into them doesn't fly. */
  static final double WHEELS_STOPPED_RPM = 100;

  /**
   * "Packed" and "full" clear on a ball leaving, B, or an LT press after LT was let go REARM_RELEASE_S or more, the
   * last only with the flywheels stopped: cleared with the wheels spinning, loading pushed the stack at its last
   * roller's power and shot the front ball out.
   */
  static boolean loadingLatchesClear(boolean newLtPress, double ltReleasedForS, boolean ejecting, boolean ballLeft,
      boolean wheelsSpinning) {
    return (newLtPress && ltReleasedForS >= StackPressure.REARM_RELEASE_S && !wheelsSpinning) || ejecting || ballLeft;
  }

  /** The intake's ease ends on an LT press after a real let-go, or once it runs free (nothing pushing back). */
  static boolean intakeEaseClears(boolean newLtPress, double ltReleasedForS, boolean runningFree) {
    return (newLtPress && ltReleasedForS >= StackPressure.REARM_RELEASE_S) || runningFree;
  }

  /**
   * The intake as LT, B and a full stack ask. A full stack stops it rather than ejecting: a 5th ball just waits at
   * the mouth, and in the auto the Pollen already taken stays in for the next volley.
   */
  static IntakeState intakeCommand(boolean full, boolean ejecting, boolean wanted) {
    return intakeCommand(full, ejecting, wanted, false);
  }

  /** The intake stops first and reverses only once it has spun down: no straight forward-to-backward on its gears. */
  static boolean reverseAllowed(double sinceForwardS) {
    return sinceForwardS >= DriverConstants.FULL_INTAKE_REVERSE_AFTER_S;
  }

  /** As above; rejecting, a full stack's intake runs backward instead of stopping. */
  static IntakeState intakeCommand(boolean full, boolean ejecting, boolean wanted, boolean rejecting) {
    if (full && !ejecting) {
      return rejecting ? IntakeState.EJECT : IntakeState.STOP;
    }
    return IntakeSubsystem.automaticState(full, ejecting, wanted);
  }

  /**
   * In the auto the last roller keeps bringing balls up between shots, against the held-back feeder, as loading does:
   * stopped (STAGE), the next ball never reached the feeder in the 0.2-0.4 s feed pulses.
   *
   * <p>The caller asks for it only once the volley's first ball has been fed. Before that, with the feeder held and
   * the aim still settling, the last roller pushed a ball out 0.5 s early in three of 30 Nov's four Solo Auto runs (a
   * flywheel dip with no feed): the first shot's miss, and a ball the count never saw.
   */
  /** A volley's first ball goes out with the balls behind it held still, so the second can't follow it through. */
  static IndexerState firstBallAlone(IndexerState command, boolean firstBallPending, double sinceFirstFeedS) {
    boolean alone = VolleyConstants.VOLLEY_FIRST_ALONE && firstBallPending && command == IndexerState.FEED
        && sinceFirstFeedS < VolleyConstants.VOLLEY_FIRST_ALONE_MAX_S;
    return alone ? IndexerState.FEED_ALONE : command;
  }

  static IndexerState autoStage(IndexerState command, boolean autonomous) {
    return autonomous && command == IndexerState.STAGE ? IndexerState.LOAD : command;
  }

  /**
   * The auto, loading with no volley asked for, stops the last roller as LT does (LOAD_LAST_ROLLER_COASTS): running,
   * it pushed two of our wall's Flower's balls past the held feeder into the wheels on the drive to the next volley
   * (30 Nov 13:09). A volley still runs it to bring the next ball up.
   */
  static boolean autoLoadCoasts(boolean autonomous, boolean fireRequested) {
    return autonomous && !fireRequested && DriverConstants.LOAD_LAST_ROLLER_COASTS;
  }

  /** The auto's agitation pauses only loading: a feed, an eject or a stop goes on as commanded. */
  static IndexerState agitated(IndexerState command, boolean paused) {
    return agitated(command, paused, false);
  }

  /** As above; with reverse the paused part runs the indexer backward, jiggling the stack, instead of stopping it. */
  static IndexerState agitated(IndexerState command, boolean paused, boolean reverse) {
    if (!paused || command != IndexerState.LOAD) {
      return command;
    }
    return reverse ? IndexerState.EJECT : IndexerState.STOP;
  }

  /**
   * LT loading runs the upstream rollers at LOAD_UPSTREAM_POWER: with IndexerServo3 added, two upstream rollers at
   * full power pushed the stack past the backward-held feeder and shot the front ball while loading. The auto keeps
   * full power to stage its next ball in time.
   */
  static double loadingIndexerPower(IndexerState command, boolean loading, boolean autonomous, double power) {
    boolean loadingCommand = command == IndexerState.LOAD || command == IndexerState.STAGE;
    return loading && !autonomous && loadingCommand ? Math.min(power, DriverConstants.LOAD_UPSTREAM_POWER) : power;
  }

  /** LT loading runs LOAD, or STAGE with the last roller stopped. */
  static boolean loadsBalls(IndexerState state) {
    return state == IndexerState.LOAD || state == IndexerState.STAGE;
  }

  /**
   * A packed stack, or any LT loading outside the auto (LOAD_LAST_ROLLER_COASTS), loads with its last roller stopped,
   * so nothing creeps the first ball into the wheels: the early rollers bring the balls up and the feeder holds them.
   */
  static IndexerState packedLoad(IndexerState command, boolean packed) {
    return packed && command == IndexerState.LOAD ? IndexerState.STAGE : command;
  }

  /** Intake protection only controls its motor; LT, eject and shot gates still control the indexer. */
  static IndexerState indexerCommand(boolean ejecting, boolean fireRequested, boolean feeding,
      double leftTrigger, boolean holdFire, boolean full) {
    if (ejecting) {
      return IndexerState.EJECT;
    }
    // Aim alone is not a request to run the indexer. An armed shot stages the upstream
    // queue through recovery gaps, with its independent last roller stopped until feeding.
    if (fireRequested && !holdFire) {
      return feeding ? IndexerState.FEED : IndexerState.STAGE;
    }
    return leftTrigger > Robot.TRIGGER_PRESSED && !full ? IndexerState.LOAD : IndexerState.STOP;
  }
}
