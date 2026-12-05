package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoField.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.auto.PymbleSequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Angles;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.field.Units;
import org.psilynx.psikit.core.Logger;

/**
 * The Pymble synergy autonomous ({@link PymbleSequence}), for one alliance, driven as {@link SoloAuto} drives the
 * same steps: the preloads from beside our Garden, the Garden, a wait at spot 5 until the partner has tipped our Cell
 * back up, the Garden's volley, our wall's Flower and its volley, and park at the loading zone's audience end.
 */
public abstract class PymbleAuto extends BaseAuto<Step, PymbleSequence> {
  private Cell upAtStart;
  private int framesAtStart;

  protected PymbleAuto(Alliance alliance) {
    super(alliance);
  }

  @Override
  protected double[] redStart() {
    return SoloSequence.START;
  }

  @Override
  protected PymbleSequence newPlan() {
    return new PymbleSequence(0);
  }

  @Override
  protected String placement() {
    String wall = alliance == Alliance.RED ? "audience" : "rear";
    return alliance + " PYMBLE: robot against the " + wall + " wall beside our Garden, its side 2 cm past the"
        + " Garden's tile, intake to the wall, camera to the Hive";
  }

  @Override
  protected String status(double t) {
    Boolean sawUp = plan.sawUp();
    return String.format(Locale.US, "PYMBLE %s  %.1f s  %d shot  aim %s  %s", plan.step(), t, plan.ballsShot(),
        aimCell(), sawUp == null ? "" : sawUp ? "CELL UP" : "NOT UP: SHOT ANYWAY");
  }

  /** Only frames from the wait's start count: our Cell up in 3 of them, or the up Cell changing to it. */
  @Override
  protected void onLoopStart(double t) {
    if (!plan.watchingHive()) {
      upAtStart = null;
      plan.hive(false);
      return;
    }
    Cell up = robot.getUpCell();
    int frames = robot.getUpCellAgreeingFrames();
    if (upAtStart == null) {
      upAtStart = up;
      framesAtStart = frames;
    }
    boolean fresh = up != upAtStart || frames - framesAtStart >= PymbleSequence.UP_FRAMES;
    plan.hive(fresh && up == PymbleSequence.cell(alliance));
  }

  @Override
  protected void onWiggle(double headingRad) {
    Logger.recordOutput("Auto/HeadingTarget", headingRad);
  }

  @Override
  protected void logExtras(double t) {
    Boolean sawUp = plan.sawUp();
    Logger.recordOutput("Auto/SynergySawUp", sawUp == null ? "" : sawUp ? "UP" : "NOT_UP");
  }

  /** The step's drive is done, as {@link SoloAuto#stepArrived}. */
  @Override
  protected boolean stepArrived(Step step, boolean facingStep, double inStepS, double robotSpeedMps) {
    FieldPose pose = pose();
    if (step == Step.DRIVE_TO_WALL_FLOWER) {
      double[] stop = AutoField.forAlliance(AutoField.WALL_FLOWER, alliance);
      boolean armRoom = Math.hypot(pose.xM - stop[0], pose.yM - stop[1]) <= SoloAuto.LOWER_ARM_FROM_M
          && Math.abs(Angles.normalize(pose.headingRad - stop[2])) <= FACE_FLOWER_RAD;
      return armRoom || !follower.following();
    }
    if (step == Step.INTAKE_WALL_FLOWER && inStepS >= FLOWER_STALL_AFTER_S && robotSpeedMps <= FLOWER_STALLED_MPS) {
      return true;
    }
    if (step == Step.SWEEP_GARDEN && inStepS >= FLOWER_STALL_AFTER_S
        && robotSpeedMps <= ScoringAuto.WALL_STOPPED_MPS) {
      return true;
    }
    if (!facingStep) {
      return !follower.following();
    }
    if (step == Step.ONTO_GARDEN_WALL && inStepS >= ScoringAuto.WALL_SETTLE_S
        && robotSpeedMps <= ScoringAuto.WALL_STOPPED_MPS) {
      return true;
    }
    double[] stop = AutoField.forAlliance(holdSpot(step), alliance);
    double within = step == Step.ONTO_GARDEN_WALL ? ScoringAuto.ONTO_WALL_M : FACE_FLOWER_M;
    return Math.hypot(pose.xM - stop[0], pose.yM - stop[1]) <= within
        && Math.abs(Angles.normalize(pose.headingRad - stop[2])) <= FACE_FLOWER_RAD;
  }

  @Override
  protected Cell aimCell() {
    return PymbleSequence.cell(alliance);
  }

  @Override
  protected double flowerHeading(Step step) {
    return step == Step.INTAKE_WALL_FLOWER ? lockedHeading(step) : Double.NaN;
  }

  @Override
  protected void startStep(Step step) {
    FieldPose now = pose();
    Pose here = new Pose(now.xM / Units.M_PER_IN, now.yM / Units.M_PER_IN, now.headingRad);
    boolean slow = step == Step.SWEEP_GARDEN || step == Step.INTAKE_WALL_FLOWER;
    drivetrain.setScale(slow ? SWEEP_POWER_SCALE : 1.0);
    boolean onWall = step == Step.ONTO_GARDEN_WALL || step == Step.SWEEP_GARDEN;
    drivetrain.setStrafeBias(onWall ? ScoringAuto.WALL_PUSH : 0.0);
    drivetrain.setForwardBias(0.0);
    lockHeading(lockedHeading(step));
    Pose spot = poseOf(PymbleSequence.shotSpot(alliance));
    Pose park = poseOf(PymbleSequence.parkSpot(alliance));
    switch (step) {
      case SHOOT_PRELOAD: // Off the wall during the spin-up, turning to the Cell on the way
        line(here, spot, true);
        break;
      case FACE_GARDEN: // Intake first along the Pollen line, clear of the wall to turn
        follower.hold(pedro(AutoField.GARDEN_IN, alliance));
        break;
      case ONTO_GARDEN_WALL: // Sideways onto the audience wall, not turning
        follower.hold(pedro(AutoField.GARDEN_WALL, alliance));
        break;
      case SWEEP_GARDEN: { // Along the wall, against it, from the line's start: Pedro closes any gap left
        Pose end = pedro(AutoField.gardenSweepEnd(), alliance);
        follower.follow(Paths.line(pedro(AutoField.GARDEN_WALL, alliance), end).constant(end.heading()));
        break;
      }
      case WAIT_FOR_UP: // Out of the corner to the spot, cameras to the Hive, and held there
      case SHOOT_GARDEN:
      case SHOOT_FLOWER:
        line(here, spot, true);
        break;
      case DRIVE_TO_WALL_FLOWER:
        line(here, pedro(AutoField.WALL_FLOWER, alliance), true);
        break;
      case LOWER_ARM_WALL: // The rest of the way to the stop, facing the Flower, the arm going down
        follower.hold(pedro(AutoField.WALL_FLOWER, alliance));
        break;
      case INTAKE_WALL_FLOWER: // Arm down, straight in still facing it
        line(here, pedro(AutoField.WALL_FLOWER_INTAKE, alliance), false);
        break;
      case BACK_FROM_WALL_FLOWER: // Arm still down, straight back out to the stop; it comes up on the next drive
        line(here, pedro(AutoField.WALL_FLOWER, alliance), false);
        break;
      case DRIVE_TO_PARK: { // Straight, or bent over our wall's Flower where straight crosses it
        double[] redFrom = AutoField.forAlliance(new double[] {now.xM, now.yM, now.headingRad}, alliance);
        if (SoloSequence.crossesWallFlower(redFrom, AutoField.EDGE_PARK_AUDIENCE) && here.distance(park) >= MIN_PATH_IN) {
          follower.follow(Paths.curve(here, pedro(SoloSequence.PARK_ENTRY_CONTROL, alliance), park)
              .linear(here.heading(), park.heading()));
        } else {
          line(here, park, true);
        }
        break;
      }
      case PARKED: // Held off our wall, square to it. Pushed off, it drives back
        follower.hold(park);
        holdPark(PymbleSequence.parkSpot(alliance));
        break;
    }
  }

  /** The heading the lock holds taking the Garden or the Flower, else NaN to leave the turn to Pedro. */
  private double lockedHeading(Step step) {
    switch (step) {
      case FACE_GARDEN:
      case ONTO_GARDEN_WALL:
      case SWEEP_GARDEN:
        return AutoField.forAlliance(AutoField.GARDEN_IN, alliance)[2];
      case LOWER_ARM_WALL:
      case INTAKE_WALL_FLOWER:
      case BACK_FROM_WALL_FLOWER:
        return AutoField.forAlliance(AutoField.WALL_FLOWER, alliance)[2];
      default:
        return Double.NaN;
    }
  }

  /** Where a facing step (red) holds. */
  private static double[] holdSpot(Step step) {
    switch (step) {
      case FACE_GARDEN:
        return AutoField.GARDEN_IN;
      case ONTO_GARDEN_WALL:
        return AutoField.GARDEN_WALL;
      default:
        return AutoField.WALL_FLOWER;
    }
  }

  private static Pose poseOf(double[] field) {
    return new Pose(field[0] / Units.M_PER_IN, field[1] / Units.M_PER_IN, field[2]);
  }
}
