package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Cell;

/**
 * The Bees synergy autonomous's steps and when each ends, without hardware:
 *
 * <ol>
 *   <li>Start as {@link SoloSequence}: against the audience wall beside our Garden. Shoot the preloads into the Cell
 *       beside the Garden ({@link SoloSequence#nearCell}) from its spot 5, Volley Tuning's most accurate spot for it.
 *   <li>Take the Garden as {@link SoloSequence} does.
 *   <li>Drive back to the same spot, back (shooter) to the Cell, and stop there holding the Garden's balls. It does
 *       not shoot them and does not park.
 * </ol>
 *
 * <p>Garden and volley timings are {@link AutoSequence}'s.
 */
public final class BeesSynergySequence implements AutoPlan<BeesSynergySequence.Step> {
  public enum Step {
    SHOOT_PRELOAD(true),
    FACE_GARDEN(false), ONTO_GARDEN_WALL(false), SWEEP_GARDEN(false),
    DRIVE_TO_SPOT(false), STOPPED(false);

    /** A volley is shot here, once the robot has stopped at the step's spot. */
    public final boolean shooting;

    Step(boolean shooting) {
      this.shooting = shooting;
    }
  }

  private Step step = Step.SHOOT_PRELOAD;
  private final StepTracker tracker;

  public BeesSynergySequence(double startS) {
    tracker = new StepTracker(startS);
  }

  /** The preloads' Cell: the one beside our Garden, red AUDIENCE, blue SCORING. */
  public static Cell cell(Alliance alliance) {
    return SoloSequence.nearCell(alliance);
  }

  /** Where the preloads are shot from and where it stops: Volley Tuning's spot 5 for {@link #cell}. */
  public static double[] shotSpot(Alliance alliance) {
    return AutoField.shotSpot(alliance, cell(alliance));
  }

  @Override
  public void update(double nowS, boolean pathDone, boolean ballLeft, boolean feederEmpty, boolean stackFull) {
    tracker.countBalls(nowS, ballLeft, feederEmpty);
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
          enter(Step.DRIVE_TO_SPOT, nowS);
        }
        break;
      case DRIVE_TO_SPOT:
        if (pathDone) {
          enter(Step.STOPPED, nowS);
        }
        break;
      case STOPPED:
        break;
    }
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

  /** Shooting: stopped at the spot for the preloads, the volley not finished. */
  @Override
  public boolean shoot(double nowS) {
    return step.shooting && tracker.arrived() && !tracker.volleyDone(nowS);
  }

  /**
   * The intake runs once stopped for the preloads, taking the Garden, and from then on: the Garden's balls would sit
   * in the intake's mouth with it off.
   */
  @Override
  public boolean intake() {
    return step != Step.SHOOT_PRELOAD || tracker.arrived();
  }

  /** True while the indexer stops in its agitation: taking the Garden, in each cycle's stop part. */
  @Override
  public boolean indexerPaused(double nowS) {
    switch (step) {
      case FACE_GARDEN:
      case ONTO_GARDEN_WALL:
      case SWEEP_GARDEN:
        return AutoSequence.agitationPaused(tracker.inStepS(nowS), AutoSequence.AGITATE_RUN_S,
            AutoSequence.AGITATE_STOP_S);
      default:
        return false;
    }
  }

  @Override
  public boolean armDown() {
    return false;
  }

  @Override
  public boolean isFacingStep() {
    return step == Step.FACE_GARDEN || step == Step.ONTO_GARDEN_WALL;
  }

  @Override
  public int ballsShot() {
    return tracker.ballsShot();
  }

  @Override
  public double arrivedForS(double nowS) {
    return tracker.arrivedForS(nowS);
  }
}
