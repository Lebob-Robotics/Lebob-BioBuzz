package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoField.pedro;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.auto.GreybacksSequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Angles;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.field.Units;
import org.psilynx.psikit.core.Logger;

/**
 * The Greybacks synergy autonomous ({@link GreybacksSequence}), for one alliance, driven as {@link BaseAuto} drives:
 * from beside the rear Flower to the spot in front of the Cell on that side, the preloads once the partner has tipped
 * it up, the rear Flower, under the Hive to the other Cell's spot and a volley, our wall's Flower, a volley from the
 * same spot, and park.
 */
public abstract class GreybacksAuto extends BaseAuto<Step, GreybacksSequence> {
  private Cell upAtStart;
  private int framesAtStart;

  protected GreybacksAuto(Alliance alliance) {
    super(alliance);
  }

  @Override
  protected double[] redStart() {
    return GreybacksSequence.START;
  }

  @Override
  protected GreybacksSequence newPlan() {
    return new GreybacksSequence(0);
  }

  @Override
  protected String placement() {
    return alliance + " GREYBACKS: robot touching the rear wall, intake to it, on the field's middle side of the"
        + " rear Flower, its side about 24 cm from the Flower's middle, not touching it";
  }

  @Override
  protected String status(double t) {
    Boolean sawUp = plan.sawUp();
    return String.format(Locale.US, "GREYBACKS %s  %.1f s  %d shot  aim %s  %s", plan.step(), t, plan.ballsShot(),
        aimCell(), sawUp == null ? "" : sawUp ? "CELL UP" : "NOT UP: SHOT ANYWAY");
  }

  /** Only frames from the start count: the preloads' Cell up in 3 of them, or the up Cell changing to it. */
  @Override
  protected void onLoopStart(double t) {
    if (!plan.watchingHive()) {
      return;
    }
    Cell up = robot.getUpCell();
    int frames = robot.getUpCellAgreeingFrames();
    if (upAtStart == null) {
      upAtStart = up;
      framesAtStart = frames;
    }
    boolean fresh = up != upAtStart || frames - framesAtStart >= SynergySequence.UP_FRAMES;
    plan.hive(fresh && up == GreybacksSequence.preloadCell(alliance));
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

  /** The step's drive is done, as {@link SynergyAuto#stepArrived}, at whichever Flower the step is for. */
  @Override
  protected boolean stepArrived(Step step, boolean facingStep, double inStepS, double robotSpeedMps) {
    double[] stop = flowerStop();
    FieldPose pose = pose();
    double offM = Math.hypot(pose.xM - stop[0], pose.yM - stop[1]);
    boolean facing = Math.abs(Angles.normalize(pose.headingRad - stop[2])) <= FACE_FLOWER_RAD;
    if (step == Step.DRIVE_TO_REAR_FLOWER || step == Step.DRIVE_TO_WALL_FLOWER) {
      return (offM <= SoloAuto.LOWER_ARM_FROM_M && facing) || !follower.following();
    }
    if ((step == Step.INTAKE_REAR_FLOWER || step == Step.INTAKE_WALL_FLOWER) && inStepS >= FLOWER_STALL_AFTER_S
        && robotSpeedMps <= FLOWER_STALLED_MPS) {
      return true; // Pushed up against the Flower short of the intake point: in it
    }
    if (!facingStep) {
      return !follower.following();
    }
    return offM <= FACE_FLOWER_M && facing;
  }

  @Override
  protected Cell aimCell() {
    return GreybacksSequence.cellFor(alliance, plan == null ? Step.DRIVE_TO_SPOT : plan.step());
  }

  @Override
  protected double flowerHeading(Step step) {
    return step == Step.INTAKE_REAR_FLOWER || step == Step.INTAKE_WALL_FLOWER ? flowerStop()[2] : Double.NaN;
  }

  /** The stop of the Flower the plan is at or going to (red: rear Flower's, else our wall's), for the alliance. */
  private double[] flowerStop() {
    return AutoField.forAlliance(plan.atRearFlower() ? AutoField.REAR_FLOWER : AutoField.WALL_FLOWER, alliance);
  }

  private double[] flowerIntake() {
    return plan.atRearFlower() ? AutoField.REAR_FLOWER_INTAKE : AutoField.WALL_FLOWER_INTAKE;
  }

  @Override
  protected void startStep(Step step) {
    FieldPose now = pose();
    Pose here = new Pose(now.xM / Units.M_PER_IN, now.yM / Units.M_PER_IN, now.headingRad);
    boolean sweeping = step == Step.INTAKE_REAR_FLOWER || step == Step.INTAKE_WALL_FLOWER;
    drivetrain.setScale(sweeping ? SWEEP_POWER_SCALE
        : step == Step.UNDER_HIVE ? GreybacksSequence.UNDER_HIVE_SCALE : 1.0);
    drivetrain.setStrafeBias(0.0);
    drivetrain.setForwardBias(0.0);
    lockHeading(lockedHeading(step));
    Pose flowerStop = poseOf(flowerStop());
    Pose park = poseOf(GreybacksSequence.parkSpot(alliance));
    switch (step) {
      case DRIVE_TO_SPOT: { // Out from the rear wall, then to the spot, without turning: turned beside the wall, a corner would hit it
        Pose offWall = pedro(GreybacksSequence.OFF_WALL, alliance);
        Pose spotFacingWall = poseOf(GreybacksSequence.preloadSpotFacingWall(alliance));
        if (here.distance(offWall) < MIN_PATH_IN) {
          line(here, spotFacingWall, false);
        } else {
          follower.follow(Paths.path(Paths.line(here, offWall).constant(offWall.heading()),
              Paths.line(offWall, spotFacingWall).constant(spotFacingWall.heading())));
        }
        break;
      }
      case WAIT_FOR_UP: // Turning in place, back (shooter and cameras) to the Cell
        follower.hold(poseOf(GreybacksSequence.preloadSpot(alliance)));
        break;
      case SHOOT_PRELOAD:
        line(here, poseOf(GreybacksSequence.preloadSpot(alliance)), true);
        break;
      case SHOOT_REAR_FLOWER: // From the Hive's end, turning on the way: HIVE_EXIT leaves room for it
      case SHOOT_WALL_FLOWER:
        line(here, poseOf(GreybacksSequence.flowerSpot(alliance)), true);
        break;
      case DRIVE_TO_REAR_FLOWER:
      case DRIVE_TO_WALL_FLOWER:
        line(here, flowerStop, true);
        break;
      case LOWER_ARM_REAR: // The rest of the way to the stop, facing the Flower, the arm going down
      case LOWER_ARM_WALL:
        follower.hold(flowerStop);
        break;
      case INTAKE_REAR_FLOWER: // Arm down, straight in still facing it
      case INTAKE_WALL_FLOWER:
        line(here, pedro(flowerIntake(), alliance), false);
        break;
      case BACK_FROM_REAR_FLOWER: // Arm still down, straight back out to the stop; it comes up on the next drive
      case BACK_FROM_WALL_FLOWER:
        line(here, flowerStop, false);
        break;
      case DRIVE_TO_HIVE: // Out from the rear Flower to the opening's end, square to it the whole way
        line(here, pedro(GreybacksSequence.HIVE_ENTRY, alliance), false);
        break;
      case UNDER_HIVE: // Straight along the centre line, square to it
        line(here, pedro(GreybacksSequence.HIVE_EXIT, alliance), false);
        break;
      case DRIVE_TO_PARK: // Turning square to our wall on the way
        line(here, park, true);
        break;
      case PARKED: // Held off our wall, square to it. Pushed off, it drives back
        follower.hold(park);
        holdPark(GreybacksSequence.parkSpot(alliance));
        break;
    }
  }

  /** The heading the lock holds from the start, at the Flowers and under the Hive, else NaN to leave the turn to Pedro. */
  private double lockedHeading(Step step) {
    switch (step) {
      case DRIVE_TO_SPOT:
        return AutoField.forAlliance(GreybacksSequence.START, alliance)[2];
      case LOWER_ARM_REAR:
      case INTAKE_REAR_FLOWER:
      case BACK_FROM_REAR_FLOWER:
      case LOWER_ARM_WALL:
      case INTAKE_WALL_FLOWER:
      case BACK_FROM_WALL_FLOWER:
        return flowerStop()[2];
      case DRIVE_TO_HIVE:
      case UNDER_HIVE:
        return AutoField.forAlliance(GreybacksSequence.HIVE_ENTRY, alliance)[2];
      default:
        return Double.NaN;
    }
  }

  private static Pose poseOf(double[] field) {
    return new Pose(field[0] / Units.M_PER_IN, field[1] / Units.M_PER_IN, field[2]);
  }
}
