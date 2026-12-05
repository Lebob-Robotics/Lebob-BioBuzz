package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;

/**
 * The Pymble synergy autonomous's steps and when each ends, without hardware. With a partner (Pymble Kids) that tips
 * the Hive back after us:
 *
 * <ol>
 *   <li>Start as {@link SoloSequence}: against the audience wall beside our Garden. Shoot the preloads into the Cell
 *       beside the Garden ({@link SoloSequence#nearCell}, up at the start) from its spot 5: our first tip.
 *   <li>Take the Garden as {@link SoloSequence} does.
 *   <li>Back at spot 5, cameras to the Hive, wait until the tags show that Cell up again (the partner has tipped it
 *       back), then shoot the Garden into it. Not up by {@link #SHOOT_BY_S}, it shoots anyway.
 *   <li>Take our wall's Flower and shoot it into the same Cell from the same spot.
 *   <li>Park just over the loading zone's audience end ({@link AutoField#EDGE_PARK_AUDIENCE}).
 * </ol>
 *
 * <p>The Garden is shot before the Flower is taken: both at once would be over the 4 a robot may control (G407). The
 * Flower is not started after {@link #LATEST_FLOWER_S}. Whatever it is doing at {@link #PARK_BY_S}, it goes to
 * park; in the Flower it starts backing out {@link AutoSequence#FLOWER_EXIT_S} before that. Garden, Flower and volley
 * timings are {@link AutoSequence}'s.
 */
public final class PymbleSequence implements AutoPlan<PymbleSequence.Step> {
  public enum Step {
    SHOOT_PRELOAD(true),
    FACE_GARDEN(false), ONTO_GARDEN_WALL(false), SWEEP_GARDEN(false),
    WAIT_FOR_UP(false),
    SHOOT_GARDEN(true),
    DRIVE_TO_WALL_FLOWER(false), LOWER_ARM_WALL(false), INTAKE_WALL_FLOWER(false), BACK_FROM_WALL_FLOWER(false),
    SHOOT_FLOWER(true),
    DRIVE_TO_PARK(false), PARKED(false);

    /** A volley is shot here, once the robot has stopped at the step's spot. */
    public final boolean shooting;

    Step(boolean shooting) {
      this.shooting = shooting;
    }
  }

  /**
   * The Garden is shot by this time whether or not the tags have shown our Cell up again: the Flower (about 5 s),
   * its volley and the park still fit.
   */
  public static double SHOOT_BY_S = 15.0;
  /** The Flower is not started after this: its 5 s and a volley would not fit before {@link #PARK_BY_S}. */
  public static double LATEST_FLOWER_S = 18.5;
  /** Latest start of the drive to park: from spot 5, 1.6 m, about 2 s. */
  public static double PARK_BY_S = 26.0;
  /** Fresh tag frames showing our Cell up, since the wait began, that end it. */
  public static int UP_FRAMES = 3;

  private Step step = Step.SHOOT_PRELOAD;
  private final StepTracker tracker;
  private boolean cellUp = false;
  private Boolean sawUp = null;

  public PymbleSequence(double startS) {
    tracker = new StepTracker(startS);
  }

  /** Every volley's Cell: the one beside our Garden, red AUDIENCE, blue SCORING. */
  public static Cell cell(Alliance alliance) {
    return SoloSequence.nearCell(alliance);
  }

  /** Where every volley is shot from, back (shooter) to the Cell: Volley Tuning's spot 5 for it. */
  public static double[] shotSpot(Alliance alliance) {
    return AutoField.shotSpot(alliance, cell(alliance));
  }

  /** Where it parks, for the alliance: {@link AutoField#EDGE_PARK_AUDIENCE}. */
  public static double[] parkSpot(Alliance alliance) {
    return AutoField.edgeParkAudience(alliance);
  }

  /** Each loop before {@link #update}: the tags' fresh frames show our Cell up. */
  public void hive(boolean ourCellUp) {
    cellUp = ourCellUp;
  }

  /** The tags' frames count toward the wait: from the Garden's corner until the Garden is shot. */
  public boolean watchingHive() {
    return step == Step.WAIT_FOR_UP;
  }

  @Override
  public void update(double nowS, boolean pathDone, boolean ballLeft, boolean feederEmpty, boolean stackFull) {
    tracker.countBalls(nowS, ballLeft, feederEmpty);
    if (inFlower() && nowS >= PARK_BY_S - AutoSequence.FLOWER_EXIT_S) {
      enter(Step.BACK_FROM_WALL_FLOWER, nowS);
      return;
    }
    if (step.ordinal() < Step.DRIVE_TO_PARK.ordinal() && nowS >= PARK_BY_S && step != Step.BACK_FROM_WALL_FLOWER) {
      enter(Step.DRIVE_TO_PARK, nowS);
      return;
    }
    tracker.arrive(nowS, pathDone, step.shooting);
    double inStepS = tracker.inStepS(nowS);
    switch (step) {
      case SHOOT_PRELOAD:
        if (tracker.volleyEnded(nowS)) {
          enter(Step.FACE_GARDEN, nowS);
        }
        break;
      case FACE_GARDEN: // pathDone here: clear of the wall and facing along the Pollen line
        if (pathDone || inStepS >= AutoSequence.FACE_GARDEN_MAX_S) {
          enter(Step.ONTO_GARDEN_WALL, nowS);
        }
        break;
      case ONTO_GARDEN_WALL: // pathDone here: against the wall at the line's start
        if (pathDone || inStepS >= AutoSequence.ONTO_WALL_MAX_S) {
          enter(Step.SWEEP_GARDEN, nowS);
        }
        break;
      case SWEEP_GARDEN:
        if (pathDone || inStepS >= AutoSequence.GARDEN_SWEEP_MAX_S) {
          enter(Step.WAIT_FOR_UP, nowS);
        }
        break;
      case WAIT_FOR_UP: // Drives to the spot, then holds there until our Cell is up
        if ((tracker.arrived() && cellUp) || nowS >= SHOOT_BY_S) {
          sawUp = cellUp;
          enter(Step.SHOOT_GARDEN, nowS);
        }
        break;
      case SHOOT_GARDEN:
        if (tracker.volleyEnded(nowS)) {
          enter(nowS >= LATEST_FLOWER_S ? Step.DRIVE_TO_PARK : Step.DRIVE_TO_WALL_FLOWER, nowS);
        }
        break;
      case DRIVE_TO_WALL_FLOWER:
        if (pathDone) {
          enter(Step.LOWER_ARM_WALL, nowS);
        }
        break;
      case LOWER_ARM_WALL: // The arm goes down from the step's start; pathDone here: at the stop facing the Flower
        if ((tracker.arrived() && inStepS >= AutoSequence.ARM_MOVE_S) || inStepS >= AutoSequence.FACE_FLOWER_MAX_S) {
          enter(Step.INTAKE_WALL_FLOWER, nowS);
        }
        break;
      case INTAKE_WALL_FLOWER:
        boolean dwelt = tracker.arrived() && tracker.arrivedForS(nowS) >= AutoSequence.FLOWER_DWELL_S;
        if (stackFull || dwelt || inStepS >= AutoSequence.FLOWER_INTAKE_S) {
          enter(Step.BACK_FROM_WALL_FLOWER, nowS);
        }
        break;
      case BACK_FROM_WALL_FLOWER: // Backed out clear of the Flower: the arm comes up on the next drive
        if (pathDone || inStepS >= AutoSequence.BACK_OUT_MAX_S) {
          boolean late = nowS >= PARK_BY_S - AutoSequence.FLOWER_EXIT_S; // No time for the volley
          enter(late ? Step.DRIVE_TO_PARK : Step.SHOOT_FLOWER, nowS);
        }
        break;
      case SHOOT_FLOWER:
        if (tracker.volleyEnded(nowS)) {
          enter(Step.DRIVE_TO_PARK, nowS);
        }
        break;
      case DRIVE_TO_PARK:
        if (pathDone) {
          enter(Step.PARKED, nowS);
        }
        break;
      case PARKED:
        break;
    }
  }

  private boolean inFlower() {
    return step == Step.LOWER_ARM_WALL || step == Step.INTAKE_WALL_FLOWER;
  }

  private void enter(Step next, double nowS) {
    step = next;
    tracker.enter(nowS, next.shooting);
  }

  @Override
  public Step step() {
    return step;
  }

  @Override
  public boolean takeNewStep() {
    return tracker.takeNewStep();
  }

  /** Shooting: stopped at the spot, its volley not finished. */
  @Override
  public boolean shoot(double nowS) {
    return step.shooting && tracker.arrived() && !tracker.volleyDone(nowS);
  }

  /**
   * The intake runs taking the Garden and the Flower, through the wait and each volley after a pickup (the Garden's
   * balls sat in the intake's mouth with it off), and once stopped for the preloads.
   */
  @Override
  public boolean intake() {
    switch (step) {
      case SHOOT_PRELOAD:
        return tracker.arrived();
      case DRIVE_TO_WALL_FLOWER:
      case DRIVE_TO_PARK:
      case PARKED:
        return false;
      default:
        return true;
    }
  }

  /** True while the indexer stops in its agitation: taking the Garden or the Flower, in each cycle's stop part. */
  @Override
  public boolean indexerPaused(double nowS) {
    switch (step) {
      case FACE_GARDEN:
      case ONTO_GARDEN_WALL:
      case SWEEP_GARDEN:
      case LOWER_ARM_WALL:
      case INTAKE_WALL_FLOWER:
        return AutoSequence.agitationPaused(tracker.inStepS(nowS), AutoSequence.AGITATE_RUN_S,
            AutoSequence.AGITATE_STOP_S);
      default:
        return false;
    }
  }

  /** The Pollen arm is down from the last of the drive to the Flower until it has backed out. */
  @Override
  public boolean armDown() {
    return step == Step.LOWER_ARM_WALL || step == Step.INTAKE_WALL_FLOWER || step == Step.BACK_FROM_WALL_FLOWER;
  }

  @Override
  public boolean isFacingStep() {
    return step == Step.FACE_GARDEN || step == Step.ONTO_GARDEN_WALL || step == Step.LOWER_ARM_WALL;
  }

  @Override
  public int ballsShot() {
    return tracker.ballsShot();
  }

  @Override
  public double arrivedForS(double nowS) {
    return tracker.arrivedForS(nowS);
  }

  /** How the wait ended: true, the tags showed our Cell up; false, {@link #SHOOT_BY_S} came first. Null before. */
  public Boolean sawUp() {
    return sawUp;
  }
}
