package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;

/**
 * The Greybacks synergy autonomous's steps and when each ends, without hardware. For a partner (Greybacks) that tips
 * the Hive our way:
 *
 * <ol>
 *   <li>Start against the rear wall, intake to it, on the field's middle side of the rear Flower ({@link #START}).
 *       Drive to Volley Tuning's spot 5 for the Cell on that side ({@link SynergySequence#cell}) without turning, and
 *       turn to it there.
 *   <li>Wait until the tags show that Cell up, then shoot the preloads into it. Not up by {@link #SHOOT_BY_S}, it
 *       shoots them anyway.
 *   <li>Take the rear Flower, as {@link SynergySequence} does.
 *   <li>Drive under the Hive along the field's centre line, square to it, to the other end ({@link #HIVE_ENTRY},
 *       {@link #HIVE_EXIT}), and shoot the Flower's balls from spot 5 for the other Cell ({@link #flowerCell}).
 *   <li>Take our wall's Flower and shoot its balls from the same spot into the same Cell.
 *   <li>Park just over the loading zone's audience end ({@link AutoField#EDGE_PARK_AUDIENCE}), below the Hive; the
 *       partner parks at its rear end.
 * </ol>
 *
 * <p>Each Flower is skipped for park when there is no longer time for it and its volley ({@link #LATEST_REAR_FLOWER_S},
 * {@link #LATEST_HIVE_S}, {@link #LATEST_WALL_FLOWER_S}). Whatever it is doing at {@link #PARK_BY_S} it goes to park,
 * except under the Hive or on the way out of it to the spot: a straight drive to park from there would hit the Hive.
 * In a Flower it starts backing out {@link AutoSequence#FLOWER_EXIT_S} before that. Flower and volley timings are
 * {@link AutoSequence}'s.
 */
public final class GreybacksSequence implements AutoPlan<GreybacksSequence.Step> {
  public enum Step {
    DRIVE_TO_SPOT(false), WAIT_FOR_UP(false),
    SHOOT_PRELOAD(true),
    DRIVE_TO_REAR_FLOWER(false), LOWER_ARM_REAR(false), INTAKE_REAR_FLOWER(false), BACK_FROM_REAR_FLOWER(false),
    DRIVE_TO_HIVE(false), UNDER_HIVE(false),
    SHOOT_REAR_FLOWER(true),
    DRIVE_TO_WALL_FLOWER(false), LOWER_ARM_WALL(false), INTAKE_WALL_FLOWER(false), BACK_FROM_WALL_FLOWER(false),
    SHOOT_WALL_FLOWER(true),
    DRIVE_TO_PARK(false), PARKED(false);

    /** A volley is shot here, once the robot has stopped at the step's spot. */
    public final boolean shooting;

    Step(boolean shooting) {
      this.shooting = shooting;
    }
  }

  /**
   * The start (red): touching the rear wall, intake to it, on the middle side of the rear Flower
   * ({@link AutoField#REAR_FLOWER_INTAKE}, y -0.61), its centre 0.47 m from the Flower's middle: its side about 9 cm
   * clear of a Flower 0.30 m across (as {@link AutoField#WALL_FLOWER_KEEP_OUT}), room for the drive out to drift
   * toward it. Estimate: measure.
   */
  public static final double[] START = {-AutoField.AT_WALL_M, -0.61 + 0.47, Math.PI};
  /**
   * The drive from the start goes straight out from the rear wall to here first, then to the spot: straight to the
   * spot, its side crossed the rear Flower. 0.40 m out, the robot's centre is past the Flower's keep-out (as
   * {@link AutoField#WALL_FLOWER_KEEP_OUT}, 0.47 m from the wall).
   */
  public static final double[] OFF_WALL = {-1.20, START[1], Math.PI};
  /**
   * Where the drive under the Hive starts (red): on the centre line, square to it, 0.40 m out from the Hive's end
   * ({@code FieldRoute.HIVE_HALF_X_M} 0.75).
   */
  public static final double[] HIVE_ENTRY = {-1.15, 0.0, Math.PI};
  /**
   * Where it ends, 0.55 m out from the other end: the drive on to the spot turns and comes back in toward the Hive
   * as it goes down, and from 1.15 m a corner of the turned robot reached the Hive in GreybacksAutoSimTest.
   */
  public static final double[] HIVE_EXIT = {1.30, 0.0, Math.PI};

  /**
   * The preloads are shot by this time whether or not the tags have shown our Cell up. Short: the two Flowers and
   * three volleys take about 25 s without a wait.
   */
  public static double SHOOT_BY_S = 4.0;
  /** The rear Flower is not started after this: it, the drive under the Hive and a volley take about 12 s. */
  public static double LATEST_REAR_FLOWER_S = 13.0;
  /** The drive under the Hive is not started after this: it and the volley take about 7 s. */
  public static double LATEST_HIVE_S = 19.0;
  /** Our wall's Flower is not started after this: it, the drive back to the spot and a volley take about 9 s. */
  public static double LATEST_WALL_FLOWER_S = 17.5;
  /** Latest start of the drive to park: from the spot beside the Garden, 1.5 m, about 2 s. */
  public static double PARK_BY_S = 26.0;
  /** Longest for the drive away from the rear wall to the spot. */
  public static double DRIVE_OUT_MAX_S = 3.0;
  /** Power scale under the Hive, so the robot keeps to the middle of the opening. */
  public static double UNDER_HIVE_SCALE = 0.8;

  private Step step = Step.DRIVE_TO_SPOT;
  private final StepTracker tracker;
  private boolean cellUp = false;
  private Boolean sawUp = null;

  public GreybacksSequence(double startS) {
    tracker = new StepTracker(startS);
  }

  /** The preloads' Cell, on the start's side: red SCORING, blue AUDIENCE. */
  public static Cell preloadCell(Alliance alliance) {
    return SynergySequence.cell(alliance);
  }

  /** Both Flowers' Cell, at the other end of the Hive: red AUDIENCE, blue SCORING. */
  public static Cell flowerCell(Alliance alliance) {
    return preloadCell(alliance).other();
  }

  /** The Cell the step shoots into, or aims at on the way. */
  public static Cell cellFor(Alliance alliance, Step step) {
    return step.ordinal() <= Step.SHOOT_PRELOAD.ordinal() ? preloadCell(alliance) : flowerCell(alliance);
  }

  /** Where the preloads are shot from, back (shooter) to their Cell: Volley Tuning's spot 5 for it. */
  public static double[] preloadSpot(Alliance alliance) {
    return AutoField.shotSpot(alliance, preloadCell(alliance));
  }

  /** The same spot still facing the rear wall, where the drive from the start ends: turned on the way, a corner would hit it. */
  public static double[] preloadSpotFacingWall(Alliance alliance) {
    double[] spot = preloadSpot(alliance);
    return new double[] {spot[0], spot[1], AutoField.forAlliance(START, alliance)[2]};
  }

  /** Where both Flowers' balls are shot from: Volley Tuning's spot 5 for their Cell, beside the Garden. */
  public static double[] flowerSpot(Alliance alliance) {
    return AutoField.shotSpot(alliance, flowerCell(alliance));
  }

  /** Where it parks, for the alliance: {@link AutoField#EDGE_PARK_AUDIENCE}, the partner at the zone's rear end. */
  public static double[] parkSpot(Alliance alliance) {
    return AutoField.edgeParkAudience(alliance);
  }

  /** Each loop before {@link #update}: the tags' fresh frames show the preloads' Cell up. */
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
      enter(atRearFlower() ? Step.BACK_FROM_REAR_FLOWER : Step.BACK_FROM_WALL_FLOWER, nowS);
      return;
    }
    if (step.ordinal() < Step.DRIVE_TO_PARK.ordinal() && nowS >= PARK_BY_S && mayLeaveForPark()) {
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
          enter(nowS >= LATEST_REAR_FLOWER_S ? Step.DRIVE_TO_PARK : Step.DRIVE_TO_REAR_FLOWER, nowS);
        }
        break;
      case DRIVE_TO_REAR_FLOWER:
        if (pathDone) {
          enter(Step.LOWER_ARM_REAR, nowS);
        }
        break;
      case DRIVE_TO_WALL_FLOWER:
        if (pathDone) {
          enter(Step.LOWER_ARM_WALL, nowS);
        }
        break;
      case LOWER_ARM_REAR: // The arm goes down from the step's start; pathDone here: at the stop facing the Flower
      case LOWER_ARM_WALL:
        if ((tracker.arrived() && inStepS >= AutoSequence.ARM_MOVE_S) || inStepS >= AutoSequence.FACE_FLOWER_MAX_S) {
          enter(step == Step.LOWER_ARM_REAR ? Step.INTAKE_REAR_FLOWER : Step.INTAKE_WALL_FLOWER, nowS);
        }
        break;
      case INTAKE_REAR_FLOWER:
      case INTAKE_WALL_FLOWER:
        boolean dwelt = tracker.arrived() && tracker.arrivedForS(nowS) >= AutoSequence.FLOWER_DWELL_S;
        if (stackFull || dwelt || inStepS >= AutoSequence.FLOWER_INTAKE_S) {
          enter(step == Step.INTAKE_REAR_FLOWER ? Step.BACK_FROM_REAR_FLOWER : Step.BACK_FROM_WALL_FLOWER, nowS);
        }
        break;
      case BACK_FROM_REAR_FLOWER: // Backed out clear of the Flower: the arm comes up on the next drive
        if (pathDone || inStepS >= AutoSequence.BACK_OUT_MAX_S) {
          enter(nowS >= LATEST_HIVE_S ? Step.DRIVE_TO_PARK : Step.DRIVE_TO_HIVE, nowS);
        }
        break;
      case DRIVE_TO_HIVE: // Only once there, square to the opening: no time limit
        if (pathDone) {
          enter(Step.UNDER_HIVE, nowS);
        }
        break;
      case UNDER_HIVE:
        if (pathDone) {
          enter(Step.SHOOT_REAR_FLOWER, nowS);
        }
        break;
      case SHOOT_REAR_FLOWER:
        if (tracker.volleyEnded(nowS)) {
          enter(nowS >= LATEST_WALL_FLOWER_S ? Step.DRIVE_TO_PARK : Step.DRIVE_TO_WALL_FLOWER, nowS);
        }
        break;
      case BACK_FROM_WALL_FLOWER:
        if (pathDone || inStepS >= AutoSequence.BACK_OUT_MAX_S) {
          boolean late = nowS >= PARK_BY_S - AutoSequence.FLOWER_EXIT_S; // No time for the volley
          enter(late ? Step.DRIVE_TO_PARK : Step.SHOOT_WALL_FLOWER, nowS);
        }
        break;
      case SHOOT_WALL_FLOWER:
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

  /**
   * A straight drive to park from here stays clear: not backing out of a Flower, not under the Hive, and not between
   * the Hive's end and the spot after it (from there, a straight drive to park crosses the Hive).
   */
  private boolean mayLeaveForPark() {
    switch (step) {
      case BACK_FROM_REAR_FLOWER:
      case BACK_FROM_WALL_FLOWER:
      case UNDER_HIVE:
        return false;
      case SHOOT_REAR_FLOWER:
        return tracker.arrived();
      default:
        return true;
    }
  }

  private boolean inFlower() {
    return step == Step.LOWER_ARM_REAR || step == Step.INTAKE_REAR_FLOWER
        || step == Step.LOWER_ARM_WALL || step == Step.INTAKE_WALL_FLOWER;
  }

  /** In one of the rear Flower's steps. */
  public boolean atRearFlower() {
    return step == Step.DRIVE_TO_REAR_FLOWER || step == Step.LOWER_ARM_REAR || step == Step.INTAKE_REAR_FLOWER
        || step == Step.BACK_FROM_REAR_FLOWER;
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

  /** The intake runs at the Flowers and through their volleys, and once stopped for the preloads. */
  @Override
  public boolean intake() {
    switch (step) {
      case SHOOT_PRELOAD: // For the 4th ball, in the intake
      case SHOOT_REAR_FLOWER:
        return tracker.arrived();
      case LOWER_ARM_REAR:
      case INTAKE_REAR_FLOWER:
      case BACK_FROM_REAR_FLOWER:
      case LOWER_ARM_WALL:
      case INTAKE_WALL_FLOWER:
      case BACK_FROM_WALL_FLOWER:
      case SHOOT_WALL_FLOWER:
        return true;
      default:
        return false;
    }
  }

  /** True while the indexer stops in its agitation, taking a Flower. */
  @Override
  public boolean indexerPaused(double nowS) {
    if (!inFlower()) {
      return false;
    }
    return AutoSequence.agitationPaused(tracker.inStepS(nowS), AutoSequence.AGITATE_RUN_S,
        AutoSequence.AGITATE_STOP_S);
  }

  /** The Pollen arm is down from the last of the drive to a Flower until it has backed out. */
  @Override
  public boolean armDown() {
    return inFlower() || step == Step.BACK_FROM_REAR_FLOWER || step == Step.BACK_FROM_WALL_FLOWER;
  }

  @Override
  public boolean isFacingStep() {
    return step == Step.LOWER_ARM_REAR || step == Step.LOWER_ARM_WALL;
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
