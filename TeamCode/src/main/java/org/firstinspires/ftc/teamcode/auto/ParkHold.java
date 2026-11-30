package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.field.FieldPose;

/**
 * Holds the parked robot on its spot at full strength: pushed off it, it drives straight back. Pedro's hold let the
 * park go, asking for 3% power 2 cm off the spot (30 Nov), which does not move the robot at all. The turn is left to
 * the heading lock.
 */
public final class ParkHold {
  private ParkHold() {}

  /** Nearer the spot than this it stands still on its brakes. */
  public static double DEADBAND_M = 0.015;
  /** The least power that moves the robot, given as soon as it is past the deadband. */
  public static double MIN_POWER = 0.12;
  /** Power per metre off the spot: full power from 18 cm. */
  public static double POWER_PER_M = 5.0;
  /** Power taken off per m/s of the robot's own speed, so it does not run through the spot into the wall. */
  public static double POWER_PER_MPS = 0.6;

  /**
   * @param velocity field-frame {vx, vy} in m/s
   * @return robot-frame {forward, left, counterclockwise}, each -1..1; the turn is 0
   */
  public static double[] powers(FieldPose pose, double[] velocity, double spotXM, double spotYM) {
    double ex = spotXM - pose.xM;
    double ey = spotYM - pose.yM;
    double off = Math.hypot(ex, ey);
    double px = -POWER_PER_MPS * velocity[0];
    double py = -POWER_PER_MPS * velocity[1];
    if (off > DEADBAND_M) {
      double push = Math.min(1.0, MIN_POWER + POWER_PER_M * off);
      px += push * ex / off;
      py += push * ey / off;
    } else if (Math.hypot(velocity[0], velocity[1]) < 0.05) {
      return new double[] {0, 0, 0}; // On the spot and still: the brakes hold it
    }
    double size = Math.hypot(px, py);
    if (size > 1.0) {
      px /= size;
      py /= size;
    }
    double cos = Math.cos(pose.headingRad);
    double sin = Math.sin(pose.headingRad);
    return new double[] {px * cos + py * sin, -px * sin + py * cos, 0};
  }
}
