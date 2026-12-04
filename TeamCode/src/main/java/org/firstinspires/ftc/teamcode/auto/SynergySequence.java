package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;

/**
 * The synergy autonomous's steps and when each ends, without hardware. Made for a partner (BotBuilders) whose auto
 * shoots into the Cell beside our Garden, the one up at the start, and tips the Hive our way:
 *
 * <ol>
 *   <li>Start in the rear corner of our wall, beside the loading zone, intake to our wall, as {@link CornerSequence}.
 *       Drive straight out to Volley Tuning's spot 5 in front of the Cell on that side ({@link #cell}) and turn to it.
 *   <li>Wait there until the tags show that Cell up, then shoot the 4 preloads into it. Not up by
 *       {@link #SHOOT_BY_S}, it shoots them anyway.
 *   <li>Take the rear Flower, 0.45 m from the spot, as {@link SoloSequence} does: the arm goes down on the last of the
 *       drive and comes up on the drive back.
 *   <li>Shoot from the same spot into the same Cell: with the preloads, 8 balls, which tips it.
 *   <li>Park at {@link AutoField#EDGE_PARK}, beside the loading zone and just over its line, leaving the zone to the
 *       partner.
 * </ol>
 *
 * <p>The Flower is not started after {@link #LATEST_FLOWER_S}: it parks instead. Whatever it is doing at
 * {@link #PARK_BY_S}, it goes to park; in the Flower it starts backing out {@link AutoSequence#FLOWER_EXIT_S} before
 * that. Flower and volley timings are {@link AutoSequence}'s.
 */
public final class SynergySequence implements AutoPlan<SynergySequence.Step> {
  public enum Step {
    DRIVE_TO_SPOT(false), WAIT_FOR_UP(false),
    SHOOT_PRELOAD(true),
    DRIVE_TO_FLOWER(false), LOWER_ARM(false), INTAKE_FLOWER(false), BACK_FROM_FLOWER(false),
    SHOOT_FLOWER(true),
    DRIVE_TO_PARK(false), PARKED(false);

    /** A volley is shot here, once the robot has stopped at the step's spot. */
    public final boolean shooting;

    Step(boolean shooting) {
      this.shooting = shooting;
    }
  }

  /**
   * The preloads are shot by this time whether or not the tags have shown our Cell up: the volley (about 3 s), the
   * Flower (about 5 s) and its volley then end by about 25 s.
   */
  public static double SHOOT_BY_S = 14.0;
  /** The Flower is not started after this: its 5 s and a volley would not fit before {@link #PARK_BY_S}. */
  public static double LATEST_FLOWER_S = 20.5;
  /** Latest start of the drive to park: 0.5 m from the spot, about 1 s. */
  public static double PARK_BY_S = 27.0;
  /** Longest for the drive out of the corner. */
  public static double DRIVE_OUT_MAX_S = 3.0;
  /** Fresh tag frames showing our Cell up, since the start, that end the wait. */
  public static int UP_FRAMES = 3;

  private Step step = Step.DRIVE_TO_SPOT;
  private final StepTracker tracker;
  private boolean cellUp = false;
  private Boolean sawUp = null;

  public SynergySequence(double startS) {
    tracker = new StepTracker(startS);
  }

  /** The Cell on the corner's side, both volleys': red SCORING, blue AUDIENCE. Down at the start. */
  public static Cell cell(Alliance alliance) {
    return SoloSequence.nearCell(alliance).other();
  }

  /** Where both volleys are shot from, back (shooter) to the Cell: Volley Tuning's spot 5 for it. */
  public static double[] shotSpot(Alliance alliance) {
    return AutoField.shotSpot(alliance, cell(alliance));
  }

  /** The same spot still facing our wall, where the drive out of the corner ends: turned in it, a corner would hit. */
  public static double[] spotFacingWall(Alliance alliance) {
    double[] spot = shotSpot(alliance);
    return new double[] {spot[0], spot[1], AutoField.forAlliance(CornerSequence.CORNER, alliance)[2]};
  }

  /** Where it parks, for the alliance: {@link AutoField#EDGE_PARK}. */
  public static double[] parkSpot(Alliance alliance) {
    return AutoField.edgePark(alliance);
  }

  /** Each loop before {@link #update}: the tags' fresh frames show our Cell up. */
  public void hive(boolean ourCellUp) {
    cellUp = ourCellUp;
  }

  /** The tags' frames count toward the wait: from the start until the preloads are shot. */
  public boolean watchingHive() {
    return step == Step.DRIVE_TO_SPOT || step == Step.WAIT_FOR_UP;
  }

  @Override
  public void update(double nowS, boolean pathDone, boolean ballLeft, boolean feederEmpty, boolean stackFull) {
    tracker.countBalls(nowS, ballLeft, feederEmpty);
    if (inFlower() && nowS >= PARK_BY_S - AutoSequence.FLOWER_EXIT_S) {
      enter(Step.BACK_FROM_FLOWER, nowS);
      return;
    }
    if (step.ordinal() < Step.DRIVE_TO_PARK.ordinal() && nowS >= PARK_BY_S && step != Step.BACK_FROM_FLOWER) {
      enter(Step.DRIVE_TO_PARK, nowS);
      return;
    }
    tracker.arrive(nowS, pathDone, step.shooting);
    double inStepS = tracker.inStepS(nowS);
    switch (step) {
      case DRIVE_TO_SPOT:
        if (pathDone || inStepS >= DRIVE_OUT_MAX_S) {
          enter(Step.WAIT_FOR_UP, nowS);
        }
        break;
      case WAIT_FOR_UP:
        if (cellUp || nowS >= SHOOT_BY_S) {
          sawUp = cellUp;
          enter(Step.SHOOT_PRELOAD, nowS);
        }
        break;
      case SHOOT_PRELOAD:
        if (tracker.volleyEnded(nowS)) {
          enter(nowS >= LATEST_FLOWER_S ? Step.DRIVE_TO_PARK : Step.DRIVE_TO_FLOWER, nowS);
        }
        break;
      case DRIVE_TO_FLOWER:
        if (pathDone) {
          enter(Step.LOWER_ARM, nowS);
        }
        break;
      case LOWER_ARM: // The arm goes down from the step's start; pathDone here: at the stop facing the Flower
        if ((tracker.arrived() && inStepS >= AutoSequence.ARM_MOVE_S) || inStepS >= AutoSequence.FACE_FLOWER_MAX_S) {
          enter(Step.INTAKE_FLOWER, nowS);
        }
        break;
      case INTAKE_FLOWER:
        boolean dwelt = tracker.arrived() && tracker.arrivedForS(nowS) >= AutoSequence.FLOWER_DWELL_S;
        if (stackFull || dwelt || inStepS >= AutoSequence.FLOWER_INTAKE_S) {
          enter(Step.BACK_FROM_FLOWER, nowS);
        }
        break;
      case BACK_FROM_FLOWER: // Backed out clear of the Flower: the arm comes up on the next drive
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
    return step == Step.LOWER_ARM || step == Step.INTAKE_FLOWER;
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

  /** The intake runs at the Flower and through its volley, and once stopped for the preloads. */
  @Override
  public boolean intake() {
    switch (step) {
      case SHOOT_PRELOAD: // For the 4th ball, in the intake
        return tracker.arrived();
      case LOWER_ARM:
      case INTAKE_FLOWER:
      case BACK_FROM_FLOWER:
      case SHOOT_FLOWER:
        return true;
      default:
        return false;
    }
  }

  /** True while the indexer stops in its agitation, taking the Flower. */
  @Override
  public boolean indexerPaused(double nowS) {
    if (!inFlower()) {
      return false;
    }
    return AutoSequence.agitationPaused(tracker.inStepS(nowS), AutoSequence.AGITATE_RUN_S,
        AutoSequence.AGITATE_STOP_S);
  }

  /** The Pollen arm is down from the last of the drive to the Flower until it has backed out. */
  @Override
  public boolean armDown() {
    return step == Step.LOWER_ARM || step == Step.INTAKE_FLOWER || step == Step.BACK_FROM_FLOWER;
  }

  @Override
  public boolean isFacingStep() {
    return step == Step.LOWER_ARM;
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
