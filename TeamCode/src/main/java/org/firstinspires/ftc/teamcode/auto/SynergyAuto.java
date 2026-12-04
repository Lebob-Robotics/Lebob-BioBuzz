package org.firstinspires.ftc.teamcode.auto;

import static org.firstinspires.ftc.teamcode.auto.AutoField.pedro;

import com.pedropathing.math.Pose;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.auto.SynergySequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Angles;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.field.Units;
import org.psilynx.psikit.core.Logger;

/**
 * The synergy autonomous ({@link SynergySequence}), for one alliance, driven as {@link BaseAuto} drives: out of the
 * rear corner to the spot in front of the Cell on that side, the preloads once the partner has tipped it up, the rear
 * Flower, a second volley from the same spot, and park.
 */
public abstract class SynergyAuto extends BaseAuto<Step, SynergySequence> {
  private Cell upAtStart;
  private int framesAtStart;

  protected SynergyAuto(Alliance alliance) {
    super(alliance);
  }

  @Override
  protected double[] redStart() {
    return CornerSequence.CORNER;
  }

  @Override
  protected SynergySequence newPlan() {
    return new SynergySequence(0);
  }

  @Override
  protected String placement() {
    return alliance + " SYNERGY: robot in the rear corner, touching our wall and the rear wall,"
        + " intake to our wall, outside the loading zone";
  }

  @Override
  protected String status(double t) {
    Boolean sawUp = plan.sawUp();
    return String.format(Locale.US, "SYNERGY %s  %.1f s  %d shot  aim %s  %s", plan.step(), t, plan.ballsShot(),
        aimCell(), sawUp == null ? "" : sawUp ? "CELL UP" : "NOT UP: SHOT ANYWAY");
  }

  /** Only frames from the start count: our Cell up in 3 of them, or the up Cell changing to it. */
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
    plan.hive(fresh && up == SynergySequence.cell(alliance));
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
    double[] stop = AutoField.forAlliance(AutoField.REAR_FLOWER, alliance);
    FieldPose pose = pose();
    double offM = Math.hypot(pose.xM - stop[0], pose.yM - stop[1]);
    boolean facing = Math.abs(Angles.normalize(pose.headingRad - stop[2])) <= FACE_FLOWER_RAD;
    if (step == Step.DRIVE_TO_FLOWER) { // Near enough the stop to lower the arm on the rest of the way
      return (offM <= SoloAuto.LOWER_ARM_FROM_M && facing) || !follower.following();
    }
    if (step == Step.INTAKE_FLOWER && inStepS >= FLOWER_STALL_AFTER_S && robotSpeedMps <= FLOWER_STALLED_MPS) {
      return true; // Pushed up against the Flower short of the intake point: in it
    }
    if (!facingStep) {
      return !follower.following();
    }
    return offM <= FACE_FLOWER_M && facing;
  }

  @Override
  protected Cell aimCell() {
    return SynergySequence.cell(alliance);
  }

  @Override
  protected double flowerHeading(Step step) {
    return step == Step.INTAKE_FLOWER ? flowerHeading() : Double.NaN;
  }

  private double flowerHeading() {
    return AutoField.forAlliance(AutoField.REAR_FLOWER, alliance)[2];
  }

  @Override
  protected void startStep(Step step) {
    FieldPose now = pose();
    Pose here = new Pose(now.xM / Units.M_PER_IN, now.yM / Units.M_PER_IN, now.headingRad);
    drivetrain.setScale(step == Step.INTAKE_FLOWER ? SWEEP_POWER_SCALE : 1.0);
    drivetrain.setStrafeBias(0.0);
    drivetrain.setForwardBias(0.0);
    lockHeading(lockedHeading(step));
    Pose spot = poseOf(SynergySequence.shotSpot(alliance));
    Pose flowerStop = pedro(AutoField.REAR_FLOWER, alliance);
    Pose park = poseOf(SynergySequence.parkSpot(alliance));
    switch (step) {
      case DRIVE_TO_SPOT: // Straight out of the corner without turning: turned in it, a corner would hit a wall
        line(here, poseOf(SynergySequence.spotFacingWall(alliance)), false);
        break;
      case WAIT_FOR_UP: // Turning in place, back (shooter and cameras) to the Cell
        follower.hold(spot);
        break;
      case SHOOT_PRELOAD:
      case SHOOT_FLOWER:
        line(here, spot, true);
        break;
      case DRIVE_TO_FLOWER:
        line(here, flowerStop, true);
        break;
      case LOWER_ARM: // The rest of the way to the stop, facing the Flower, the arm going down
        follower.hold(flowerStop);
        break;
      case INTAKE_FLOWER: // Arm down, straight in still facing it
        line(here, pedro(AutoField.REAR_FLOWER_INTAKE, alliance), false);
        break;
      case BACK_FROM_FLOWER: // Arm still down, straight back out to the stop; it comes up on the next drive
        line(here, flowerStop, false);
        break;
      case DRIVE_TO_PARK: // Turning square to our wall on the way
        line(here, park, true);
        break;
      case PARKED: // Held off our wall, square to it. Pushed off, it drives back
        follower.hold(park);
        holdPark(SynergySequence.parkSpot(alliance));
        break;
    }
  }

  /** The heading the lock holds out of the corner and taking the Flower, else NaN to leave the turn to Pedro. */
  private double lockedHeading(Step step) {
    switch (step) {
      case DRIVE_TO_SPOT:
        return AutoField.forAlliance(CornerSequence.CORNER, alliance)[2];
      case LOWER_ARM:
      case INTAKE_FLOWER:
      case BACK_FROM_FLOWER:
        return flowerHeading();
      default:
        return Double.NaN;
    }
  }

  private static Pose poseOf(double[] field) {
    return new Pose(field[0] / Units.M_PER_IN, field[1] / Units.M_PER_IN, field[2]);
  }
}
