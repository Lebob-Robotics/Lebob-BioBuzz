package org.firstinspires.ftc.teamcode.shooting.feed;

/**
 * Feeds one ball at a time, each at full flywheel speed.
 *
 * <p>Waits until the wheels have held speed for {@link #READY_SECONDS}, then feeds without
 * stopping until a ball goes through. The ball shows up as the wheels dropping more than
 * {@link #DIP_RPM}. The feed then pauses until the wheels are back up to speed before the next ball.
 *
 * <p>The hub's speed reading moves in steps of about 60 RPM. Gating every loop on a ±50 RPM band
 * started and stopped the feed every few loops, so each ball got a different push. The wheels
 * also lost about 430 RPM per ball, so a ball fed straight after another left slower.
 */
public final class OneBallFeedGate {
  public static double READY_SECONDS = 0.10;
  public static double DIP_RPM = 200;
  // A ball also counts as gone once the wheels fall this far below their highest reading since the feed began.
  // Below target alone missed balls fed with the wheels above it, so the feed ran on and pushed a second ball out.
  // The reading steps by about 60 RPM
  public static double DIP_FROM_PEAK_RPM = 150;
  // Each pulse after a pause with no ball out runs this much longer, so a ball sitting further back still goes
  public static double PULSE_GROWTH_S = 0.10;
  public static double PULSE_LIMIT_S = 1.0;

  // PAUSED: the pulse ran out with no dip seen yet; waits for the dip of a ball already on its way
  private enum State { WAITING, FEEDING, PAUSED, RECOVERING, DONE } // DONE: one-ball mode, until released or it ends

  private final double readySeconds;
  private final double stopUnreadyAfterS;
  private double pulseS;
  private final double pauseS;
  private final double minGapS;
  private final boolean confirmedDip;
  // A volley's ball counts once the wheels are this far below target and have fallen this far from their highest
  // reading in the feed. Under target alone counted dry pulses as balls; a bigger fall from the peak missed real
  // balls, mostly the last, costing a pause and a retry and letting a second ball follow unseen. The wheels at rest
  // wander 60 under to 66 over, so 170 can't come from wandering
  // 90 from 150 on 1 Dec: the flywheels fitted that day hold on the target and a ball takes them only 45-176 under
  // it (229-393 from the peak), where the ones before sat 30-60 under and fell 300-430
  public static double VOLLEY_DIP_RPM = 90;
  public static double VOLLEY_PEAK_DROP_RPM = 170;
  private double minFeedSpacingS = 0;
  private boolean pulsing = true;
  private double lastFeedStartS = Double.NEGATIVE_INFINITY;
  private State state = State.WAITING;
  private double readySinceS = Double.NaN;
  private double feedingSinceS = Double.NaN;
  private double pausedSinceS = Double.NaN;
  private double ballLeftAtS = Double.NEGATIVE_INFINITY;
  private double peakRpm;
  private double feedTargetRpm = Double.NaN; // The target as this feed started
  private boolean watchingAfterStop; // PAUSED after a feed was cut short, not after a full pulse
  private int emptyPulses;
  private boolean ballLeft;
  private boolean feedStarted;
  // Counted from when held goes true until it is released: one press of the trigger
  private int feedStarts;
  private int ballsLeft;
  private double peakAtLeaveRpm = Double.NaN; // The wheels' highest reading in the feed of the last ball seen leaving
  private double troughRpm = Double.NaN; // Their lowest since it left
  private double leadBelowRpm = 0; // 0: after a ball, the next feeds only once the wheels are back in the band

  /** Waits {@link #READY_SECONDS}. */
  public OneBallFeedGate() {
    this(Double.NaN);
  }

  /** @param readySeconds how long the wheels must hold speed before a feed, or NaN for {@link #READY_SECONDS} */
  public OneBallFeedGate(double readySeconds) {
    this(readySeconds, Double.POSITIVE_INFINITY);
  }

  /**
   * @param stopUnreadyAfterS a feed that has gone this long without a ball leaving stops once no longer
   *                          ready, and waits for ready again. Otherwise an empty feeder kept running, and
   *                          the next ball loaded went straight out whatever the aim
   */
  public OneBallFeedGate(double readySeconds, double stopUnreadyAfterS) {
    this(readySeconds, stopUnreadyAfterS, Double.POSITIVE_INFINITY, 0, 0);
  }

  /**
   * @param pulseS  the longest a feed runs before a ball is seen leaving; it then stops and waits up to
   *                {@code pauseS} for the dip of a ball already on its way, and otherwise feeds again once ready.
   *                The speed reading shows a ball 0.1-0.17 s after it left, by when the feeder had pushed the
   *                next one into the wheels
   * @param minGapS the shortest time from one ball leaving to the next feed
   */
  public OneBallFeedGate(double readySeconds, double stopUnreadyAfterS, double pulseS, double pauseS,
      double minGapS) {
    this(readySeconds, stopUnreadyAfterS, pulseS, pauseS, minGapS, false);
  }

  /** Volley confirmation requires both a loaded speed below target and a substantial fall from the peak. */
  public OneBallFeedGate(double readySeconds, double stopUnreadyAfterS, double pulseS, double pauseS,
      double minGapS, boolean confirmedDip) {
    this.confirmedDip = confirmedDip;
    this.readySeconds = readySeconds;
    this.stopUnreadyAfterS = stopUnreadyAfterS;
    this.pulseS = pulseS;
    this.pauseS = pauseS;
    this.minGapS = minGapS;
  }

  /**
   * @param held       the driver wants to shoot
   * @param atSpeed    both wheels inside the shot's RPM tolerance this loop
   * @param rpm        mean wheel speed
   * @param targetRpm  the speed the wheels are held at
   * @return whether to run the feeder and indexer this loop
   */
  public boolean update(double nowS, boolean held, boolean atSpeed, double rpm, double targetRpm) {
    return update(nowS, held, atSpeed, rpm, targetRpm, false);
  }

  /**
   * As above.
   *
   * @param oneBall stop after the first ball until {@code held} is released, so each press shoots one. Once
   *                this goes false with {@code held} still true (RT pulled while RB is held), feeding resumes
   */
  public boolean update(double nowS, boolean held, boolean atSpeed, double rpm, double targetRpm,
      boolean oneBall) {
    return update(nowS, held, atSpeed, rpm, targetRpm, oneBall, false);
  }

  /**
   * As above.
   *
   * @param shotLost the shot went bad after the feed started (aim, hood or a valid shot lost, not the wheel
   *                 speed, whose reading steps): a feed with no ball out yet stops and waits for ready again
   */
  public boolean update(double nowS, boolean held, boolean atSpeed, double rpm, double targetRpm,
      boolean oneBall, boolean shotLost) {
    return update(nowS, held, atSpeed, rpm, targetRpm, oneBall, shotLost, false);
  }

  /**
   * As above.
   *
   * @param readyButWheels everything but the wheel speed is ready (aim, hood, heading, steady): with a lead set
   *                       ({@link #setLeadBelowRpm}), the ball after one that left feeds while the wheels recover
   */
  public boolean update(double nowS, boolean held, boolean atSpeed, double rpm, double targetRpm,
      boolean oneBall, boolean shotLost, boolean readyButWheels) {
    ballLeft = false;
    feedStarted = false;
    if (!atSpeed) {
      readySinceS = Double.NaN;
    } else if (Double.isNaN(readySinceS)) {
      readySinceS = nowS;
    }
    double waitS = Double.isNaN(readySeconds) ? READY_SECONDS : readySeconds;
    boolean steady = !Double.isNaN(readySinceS) && nowS - readySinceS >= waitS;

    if (!held) {
      state = State.WAITING;
      emptyPulses = 0;
      feedStarts = 0;
      ballsLeft = 0;
      peakAtLeaveRpm = Double.NaN;
      troughRpm = Double.NaN;
      return false;
    }
    if (!Double.isNaN(troughRpm)) {
      troughRpm = Math.min(troughRpm, rpm);
    }
    if (state == State.DONE && !oneBall) {
      state = State.WAITING;
    }
    switch (state) {
      case WAITING:
      case RECOVERING:
        if ((steady || lead(readyButWheels, rpm, targetRpm)) && nowS - ballLeftAtS >= minGapS && nowS - lastFeedStartS >= minFeedSpacingS) {
          state = State.FEEDING;
          feedStarted = true;
          feedStarts++;
          feedingSinceS = nowS;
          lastFeedStartS = nowS;
          peakRpm = rpm;
          feedTargetRpm = targetRpm;
        }
        break;
      case FEEDING:
        peakRpm = Math.max(peakRpm, rpm);
        if (dipped(rpm, targetRpm)) {
          leave(nowS, oneBall, rpm);
        } else if (shotLost || (!atSpeed && nowS - feedingSinceS >= stopUnreadyAfterS)) {
          // The feed stops, but a ball already past the feeder still goes: its dip is watched for as after a pulse.
          // Straight to WAITING, a volley on the move lost its aim mid-feed, its balls left unseen and the count
          // stayed at 4, so the intake kept pushing balls away (1 Dec 140449 at 42.5-43.8 s)
          // Only a volley's gate: an aimed shot's feeds again the moment it is ready
          state = confirmedDip ? State.PAUSED : State.WAITING;
          pausedSinceS = nowS;
          watchingAfterStop = confirmedDip;
        } else if (pulsing
            && nowS - feedingSinceS >= Math.min(PULSE_LIMIT_S, pulseS + emptyPulses * PULSE_GROWTH_S)) {
          state = State.PAUSED;
          pausedSinceS = nowS;
          watchingAfterStop = false;
        }
        break;
      case PAUSED:
        if (dipped(rpm, targetRpm)) {
          leave(nowS, oneBall, rpm);
        } else if (nowS - pausedSinceS >= pauseS) {
          if (!watchingAfterStop) {
            emptyPulses++; // A whole pulse with no ball; a feed cut short says nothing about the feeder
          }
          watchingAfterStop = false;
          state = State.WAITING;
        }
        break;
      case DONE:
        break;
    }
    return state == State.FEEDING;
  }

  /**
   * The next ball may start while the wheels recover from the last: they are back within the lead of the target and
   * rising, so the 0.26 s the ball takes from its held-back spot to the wheels overlaps their last climb. Waiting for
   * the band first slowed each later ball of a volley, and balls fed early left at the same speeds as the rest.
   */
  private boolean lead(boolean readyButWheels, double rpm, double targetRpm) {
    return state == State.RECOVERING && leadBelowRpm > 0 && readyButWheels && ballsLeft > 0
        && Double.isFinite(rpm) && Double.isFinite(targetRpm) && rpm >= targetRpm - leadBelowRpm && rpm > troughRpm;
  }

  /** How far under target the wheels may still be when the next ball of a burst starts; 0 waits for the band. */
  public void setLeadBelowRpm(double rpm) {
    leadBelowRpm = rpm;
  }

  private boolean dipped(double rpm, double targetRpm) {
    if (!Double.isFinite(rpm) || !Double.isFinite(targetRpm) || targetRpm <= 0) { return false; }
    if (confirmedDip) {
      // Under the target as it was when the feed started, if that was higher: driving at the Hive the target falls
      // during the feed, and a ball's dip then ends less far under it
      double under = Double.isFinite(feedTargetRpm) ? Math.max(targetRpm, feedTargetRpm) : targetRpm;
      return rpm < under - VOLLEY_DIP_RPM && rpm < peakRpm - VOLLEY_PEAK_DROP_RPM;
    }
    return rpm < targetRpm - DIP_RPM || rpm < peakRpm - DIP_FROM_PEAK_RPM;
  }

  private void leave(double nowS, boolean oneBall, double rpm) {
    state = oneBall ? State.DONE : State.RECOVERING;
    ballLeft = true;
    ballsLeft++;
    peakAtLeaveRpm = peakRpm;
    troughRpm = rpm;
    ballLeftAtS = nowS;
    readySinceS = Double.NaN;
    emptyPulses = 0;
  }

  /**
   * The shortest time from one feed starting to the next, from now on, whether or not a ball was seen leaving.
   * A feed whose ball the speed reading missed otherwise refeeds after the pause alone.
   */
  public void setMinFeedSpacingS(double minFeedSpacingS) {
    this.minFeedSpacingS = minFeedSpacingS;
  }

  /**
   * The longest a feed runs before pausing for its ball's dip, from now on. The dip shows a ball 0.1-0.17 s
   * after it left, and a second ball loaded tight behind the first went into the wheels with it.
   */
  public void setPulseS(double pulseS) {
    this.pulseS = pulseS;
  }

  /**
   * False: a feed runs until its ball leaves, with no pulse and pause. Each pause stopped the last roller and ran the
   * feeder back, and a ball slow to come up sat there for 4-6 s of pulses (19 Nov Volley Tuning).
   */
  public void setPulsing(boolean pulsing) {
    this.pulsing = pulsing;
  }

  /** For the log: WAITING, FEEDING, PAUSED, RECOVERING or DONE. */
  public String stateName() {
    return state.name();
  }

  /**
   * True once a pulse and its pause have passed with no ball out, until one leaves: the next ball is further back,
   * so the feeder should stop between pulses rather than hold backward and pull it back each time, which rocked the
   * last ball at the bottom of the indexer.
   */
  public boolean feederEmpty() {
    return emptyPulses > 0;
  }

  /** True on the loop a ball was seen leaving (the wheels dipped). */
  public boolean ballLeft() {
    return ballLeft;
  }

  /** Feeds started since the trigger was pressed; 0 while it is released. */
  public int feedStarts() {
    return feedStarts;
  }

  /** Balls seen leaving (dips) since the trigger was pressed; 0 while it is released. */
  public int ballsLeft() {
    return ballsLeft;
  }

  /** The wheels' highest reading during the feed of the last ball seen leaving: about the speed it left at. NaN if none. */
  public double peakAtLeaveRpm() {
    return peakAtLeaveRpm;
  }

  /**
   * How far the wheels have fallen from {@link #peakAtLeaveRpm} since the last ball left, so far: it grows until they
   * recover. A dip much deeper than one ball's is two balls leaving together. NaN if none has left.
   */
  public double lastDipDepthRpm() {
    return peakAtLeaveRpm - troughRpm;
  }

  /** True on the loop feeding started at full speed: the moment to record the shot's speed and angle. */
  public boolean feedStarted() {
    return feedStarted;
  }
}
