package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoField.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.auto.BeesSynergySequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Angles;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.field.Units;

/**
 * The Bees synergy autonomous ({@link BeesSynergySequence}), for one alliance, driven as {@link PymbleAuto} drives
 * the same steps: the preloads from beside our Garden at spot 5, the Garden, then back to spot 5 and stopped there.
 * No park.
 */
public abstract class BeesSynergyAuto extends BaseAuto<Step, BeesSynergySequence> {
  protected BeesSynergyAuto(Alliance alliance) {
    super(alliance);
  }

  @Override
  protected double[] redStart() {
    return SoloSequence.START;
  }

  @Override
  protected BeesSynergySequence newPlan() {
    return new BeesSynergySequence(0);
  }

  @Override
  protected String placement() {
    String wall = alliance == Alliance.RED ? "audience" : "rear";
    return alliance + " BEES SYNERGY: robot against the " + wall + " wall beside our Garden, its side 2 cm past the"
        + " Garden's tile, intake to the wall, camera to the Hive";
  }

  @Override
  protected String status(double t) {
    return String.format(Locale.US, "BEES %s  %.1f s  %d shot  aim %s", plan.step(), t, plan.ballsShot(), aimCell());
  }

  /** The step's drive is done, as {@link PymbleAuto#stepArrived}. */
  @Override
  protected boolean stepArrived(Step step, boolean facingStep, double inStepS, double robotSpeedMps) {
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
    FieldPose pose = pose();
    double[] stop = AutoField.forAlliance(step == Step.ONTO_GARDEN_WALL ? AutoField.GARDEN_WALL : AutoField.GARDEN_IN,
        alliance);
    double within = step == Step.ONTO_GARDEN_WALL ? ScoringAuto.ONTO_WALL_M : FACE_FLOWER_M;
    return Math.hypot(pose.xM - stop[0], pose.yM - stop[1]) <= within
        && Math.abs(Angles.normalize(pose.headingRad - stop[2])) <= FACE_FLOWER_RAD;
  }

  @Override
  protected Cell aimCell() {
    return BeesSynergySequence.cell(alliance);
  }

  @Override
  protected double flowerHeading(Step step) {
    return Double.NaN;
  }

  @Override
  protected void startStep(Step step) {
    FieldPose now = pose();
    Pose here = new Pose(now.xM / Units.M_PER_IN, now.yM / Units.M_PER_IN, now.headingRad);
    drivetrain.setScale(step == Step.SWEEP_GARDEN ? SWEEP_POWER_SCALE : 1.0);
    boolean onWall = step == Step.ONTO_GARDEN_WALL || step == Step.SWEEP_GARDEN;
    drivetrain.setStrafeBias(onWall ? ScoringAuto.WALL_PUSH : 0.0);
    drivetrain.setForwardBias(0.0);
    boolean garden = step == Step.FACE_GARDEN || step == Step.ONTO_GARDEN_WALL || step == Step.SWEEP_GARDEN;
    lockHeading(garden ? AutoField.forAlliance(AutoField.GARDEN_IN, alliance)[2] : Double.NaN);
    double[] spotField = BeesSynergySequence.shotSpot(alliance);
    Pose spot = new Pose(spotField[0] / Units.M_PER_IN, spotField[1] / Units.M_PER_IN, spotField[2]);
    switch (step) {
      case SHOOT_PRELOAD: // Off the wall during the spin-up, turning to the Cell on the way
      case DRIVE_TO_SPOT: // Out of the Garden's corner, back to the Cell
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
      case STOPPED: // Held on the spot, square to the Cell, until AUTO ends
        follower.hold(spot);
        lockHeading(spotField[2]);
        break;
    }
  }
}
