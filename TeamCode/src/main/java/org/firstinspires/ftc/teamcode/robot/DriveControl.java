package org.firstinspires.ftc.teamcode.robot;

import java.util.ArrayDeque;
import org.firstinspires.ftc.teamcode.control.HeadingHold;
import org.firstinspires.ftc.teamcode.control.SpeedLimitGovernor;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.robot.Robot.AutoDriver;
import org.firstinspires.ftc.teamcode.shooting.Aim;
import org.firstinspires.ftc.teamcode.shooting.FireConstants;
import org.firstinspires.ftc.teamcode.shooting.SotmSpeedLimit;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.psilynx.psikit.core.Logger;

/**
 * How the Robot drives each loop: the driver's sticks or a script's, RB's position hold, the heading lock while
 * aiming and the heading hold otherwise, the Scoring Auto's powers, and whether the drive is steady enough to fire.
 */
final class DriveControl {
  /** Feedforward cap: very close to the Cell the lock heading can swing faster than the robot can turn. */
  private static final double MAX_LOCK_RATE_RAD_S = 3.0;
  /** Share of each loop's new sideways-turn rate taken in: it comes from differenced odometry velocity. */
  private static final double TURNING_RATE_SMOOTHING = 0.5;
  // RB's position hold: field-frame power toward the anchor, less a share of the speed to damp it
  private static final double HOLD_DEADBAND_M = 0.02;
  private static final double HOLD_GAIN_PER_M = 2.5;
  private static final double HOLD_MIN_POWER = 0.08; // Gets the wheels past their friction
  private static final double HOLD_MAX_POWER = 0.4;
  private static final double HOLD_DAMPING_S = 0.3;
  // A scripted hold point rests the wheels near it: holding there, too weak to move the robot, stalled them with
  // a whine. Pushed past RETURN it drives back to DONE, its least power rising until the robot moves
  private static final double HOLD_POINT_RETURN_M = 0.04;
  private static final double HOLD_POINT_DONE_M = 0.015;
  private static final double HOLD_POINT_BOOST_PER_S = 0.3;
  private static final double HOLD_POINT_MOVING_MPS = 0.05;

  private final Robot robot;
  boolean steadyGateBypassed = false; // SOTM Tuning's passes that fire mid-change
  double[] steadyStickReference; // SOTM Tuning: the plan's stick size, without its tracking corrections
  double[] driveOverride = null; // Field-frame stick {+x, +y} for a scripted drive; null for the driver's
  private double holdAnchorX = Double.NaN; // Where RB holds the robot; NaN while not holding
  private double holdAnchorY = Double.NaN;
  private boolean rbHold; // The hold is RB's (or a counted shot's): DriverConstants' RB_HOLD, at full power
  private boolean brakedForHold; // The drive brake was turned on for RB's hold
  private boolean brakeBeforeHold; // ...and goes back to this when it ends
  double[] holdPoint = null; // A scripted field spot held while no drive is scripted; null for none
  boolean sticksLocked = false; // The drive and turn sticks do nothing
  double turnOverride = 0; // Turn stick for a scripted turn while the sticks are locked
  private boolean holdPointReturning = false;
  private double holdPointStuckSinceS;
  // Rate the aimed shot's sideways turn changes, smoothed, for the fire check and the heading lock
  double turningRateRadPerSec = 0.0;
  private double lastTurningRad = Double.NaN;
  private double lastTurningS = Double.NaN;
  private boolean lastTurningBackward = false;
  final HeadingHold headingHold = new HeadingHold();
  private double feedCommitUntilS = Double.NEGATIVE_INFINITY;
  private double[] committedTranslation; // Held while a fed ball is still in the shooter; null otherwise
  private double committedSinceS;
  private double[] lastTranslation = {0.0, 0.0};
  private final SpeedLimitGovernor speedLimit = new SpeedLimitGovernor();
  AutoDriver autoDriver = null;
  /** A heading the auto wants held with the heading lock instead of Pedro's turn, or NaN. */
  double autoHeadingRad = Double.NaN;
  double autoHeadingRateRadPerSec = 0.0;
  private double[] steadyStick = {0.0, 0.0};
  private double steadyStickSinceS = Double.NEGATIVE_INFINITY;
  private final ArrayDeque<double[]> velocityHistory = new ArrayDeque<>(); // {t, x, y}

  DriveControl(Robot robot) {
    this.robot = robot;
  }

  /** The pose was corrected, not moved: RB's held spot moves with it. */
  void shiftHoldAnchor(double dxM, double dyM) {
    holdAnchorX += dxM;
    holdAnchorY += dyM;
  }

  /** RB holds the robot where it was pressed; a scripted hold point holds it there while no drive is scripted. */
  void updateHoldAnchor(boolean holdShot, FieldPose pose) {
    if (!holdShot) {
      holdAnchorX = Double.NaN;
      holdAnchorY = Double.NaN;
    } else if (Double.isNaN(holdAnchorX)) {
      holdAnchorX = pose.xM;
      holdAnchorY = pose.yM;
    }
    if (holdPoint != null && driveOverride == null) {
      holdAnchorX = holdPoint[0];
      holdAnchorY = holdPoint[1];
    }
    rbHold = holdShot && isHolding() && !(holdPoint != null && driveOverride == null);
    // Braked, so a shove between the hold's corrections doesn't roll the wheels
    if (rbHold != brakedForHold) {
      if (rbHold) {
        brakeBeforeHold = robot.drive.isBrake();
        robot.drive.setBrake(true);
      } else {
        robot.drive.setBrake(brakeBeforeHold);
      }
      brakedForHold = rbHold;
    }
  }

  /** A ball started to feed: the drive keeps its translation until the ball is out (FEED_COMMIT_S). */
  void commitFeed() {
    feedCommitUntilS = robot.clock.seconds() + FireConstants.FEED_COMMIT_S;
  }

  /** Drives this loop: the auto's powers while an AutoDriver is set, else the sticks or a script. */
  void update(boolean aiming, Aim aim, double lockRateRadPerSec, FieldPose pose, double[] velocity) {
    if (autoDriver != null) {
      driveAuto(aiming, aim, lockRateRadPerSec, pose, velocity);
    } else {
      updateDrive(aiming, aim, lockRateRadPerSec, pose, velocity[2]);
    }
  }

  /**
   * Rate the aimed lock heading moves, CCW positive, for the heading lock's feedforward. 0 when not aiming.
   * The direction to the Cell's rate comes from the velocity; the shooter's sideways turn changes with the
   * acceleration, so its rate is taken loop to loop and smoothed.
   */
  double updateLockRate(boolean aiming, Aim aim) {
    double nowS = robot.clock.seconds();
    if (!aiming || aim == null || aim.backward != lastTurningBackward) {
      turningRateRadPerSec = 0.0;
      lastTurningRad = Double.NaN;
    } else if (!Double.isNaN(lastTurningRad) && nowS - lastTurningS > 1e-3) {
      double rate = (aim.shot.turningRad - lastTurningRad) / (nowS - lastTurningS);
      rate = Math.max(-MAX_LOCK_RATE_RAD_S, Math.min(MAX_LOCK_RATE_RAD_S, rate));
      turningRateRadPerSec += TURNING_RATE_SMOOTHING * (rate - turningRateRadPerSec);
    }
    if (aiming && aim != null) {
      lastTurningRad = aim.shot.turningRad;
      lastTurningS = nowS;
      lastTurningBackward = aim.backward;
    }
    double lockRateRadPerSec = !aiming || aim == null ? 0.0
        : Math.max(-MAX_LOCK_RATE_RAD_S, Math.min(MAX_LOCK_RATE_RAD_S, aim.lockRateRadPerSec + turningRateRadPerSec));
    Logger.recordOutput("Drive/HeadingLock/TargetRateRadPerSec", lockRateRadPerSec);
    Logger.recordOutput("SOTM/TurningRateRadPerSec", turningRateRadPerSec);
    return lockRateRadPerSec;
  }

  /**
   * True once the drive command has held still long enough for the robot to reach its speed, and the robot is no
   * longer speeding up or slowing down: a shot is aimed for the speed now, so it must still be the speed at release.
   */
  boolean updateMotionSteady(boolean aiming, double[] velocity) {
    double nowS = robot.clock.seconds();
    double maxPower = aiming ? DriverConstants.AIM_DRIVE_MAX_POWER : 1.0;
    // Held on the spot the driver asks for no motion; the hold's own corrections show up as acceleration
    double[] stick = isHolding() ? new double[] {0, 0}
        : driveOverride != null && steadyStickReference != null ? steadyStickReference
        : stickTranslation(maxPower);
    if (Math.hypot(stick[0] - steadyStick[0], stick[1] - steadyStick[1]) > FireConstants.FIRE_STICK_CHANGE) {
      steadyStick = stick;
      steadyStickSinceS = nowS;
    }
    velocityHistory.addLast(new double[] {nowS, velocity[0], velocity[1]});
    while (velocityHistory.size() > 2 && nowS - velocityHistory.peekFirst()[0] > FireConstants.ACCEL_WINDOW_S) {
      velocityHistory.removeFirst();
    }
    double[] oldest = velocityHistory.peekFirst();
    double spanS = nowS - oldest[0];
    double accelMps2 = spanS > 0.02 ? Math.hypot(velocity[0] - oldest[1], velocity[1] - oldest[2]) / spanS : 0.0;
    // With the drive power slewed while aiming a stick that moves changes the speed slowly enough already, so only
    // the measured acceleration is checked: a driver's stick is never still for long
    boolean stickSteady = (aiming && DriverConstants.AIM_STICK_SLEW_PER_S > 0 && !isHolding())
        || nowS - steadyStickSinceS >= FireConstants.FIRE_STEADY_STICK_S;
    boolean steady = stickSteady
        && accelMps2 <= FireConstants.MAX_ACCEL_TO_FIRE_MPS2
        && robot.aimSelector.aimVelocityLagMps <= FireConstants.MAX_AIM_VELOCITY_LAG_MPS;
    Logger.recordOutput("SOTM/AccelMps2", accelMps2);
    Logger.recordOutput("SOTM/Gate/Steady", steady);
    Logger.recordOutput("SOTM/Gate/SteadyBypassed", steadyGateBypassed);
    // Aimed for where it will stop, the shot is wrong until it has
    return (steady || steadyGateBypassed) && !robot.aimSelector.aimingForStop;
  }

  /** {forward, right} for the drive, from the left stick or, while one is set, {@link Robot#setDriveOverride}. */
  private double[] stickTranslation(double maxPower) {
    if (driveOverride == null && sticksLocked) {
      return new double[] {0, 0};
    }
    if (driveOverride == null) {
      return MecanumDriveSubsystem.shapeTranslation(-robot.driver.left_stick_y, robot.driver.left_stick_x, maxPower);
    }
    double f = robot.driverForwardHeadingRad();
    double forward = driveOverride[0] * Math.cos(f) + driveOverride[1] * Math.sin(f);
    double right = driveOverride[0] * Math.sin(f) - driveOverride[1] * Math.cos(f);
    return MecanumDriveSubsystem.shapeTranslation(forward, right, maxPower);
  }

  boolean isHolding() { return !Double.isNaN(holdAnchorX); }

  /** Field {x, y} RB holds the robot at; null while not holding. */
  double[] holdAnchor() { return isHolding() ? new double[] {holdAnchorX, holdAnchorY} : null; }

  /** {forward, right} power back to a scripted hold's spot, damped by the speed. Not curved as a stick is. */
  private double[] holdTranslation(FieldPose pose, double minPower) {
    return holdTranslation(pose, HOLD_DEADBAND_M, minPower, HOLD_GAIN_PER_M, HOLD_DAMPING_S * HOLD_GAIN_PER_M,
        HOLD_MAX_POWER);
  }

  /** RB's hold: as {@link #holdTranslation}, as stiff as {@link DriverConstants}' RB_HOLD settings, to full power. */
  private double[] rbHoldTranslation(FieldPose pose) {
    return holdTranslation(pose, DriverConstants.RB_HOLD_DEADBAND_M, DriverConstants.RB_HOLD_MIN_POWER,
        DriverConstants.RB_HOLD_POWER_PER_M, DriverConstants.RB_HOLD_DAMPING_PER_MPS, DriverConstants.RB_HOLD_MAX_POWER);
  }

  private double[] holdTranslation(FieldPose pose, double deadbandM, double minPower, double powerPerM,
      double dampingPerMps, double maxPower) {
    double ex = holdAnchorX - pose.xM;
    double ey = holdAnchorY - pose.yM;
    double away = Math.hypot(ex, ey);
    double vx = -dampingPerMps * robot.lastVelocity[0];
    double vy = -dampingPerMps * robot.lastVelocity[1];
    if (away > deadbandM) {
      double power = Math.min(maxPower, minPower + powerPerM * (away - deadbandM));
      vx += ex / away * power;
      vy += ey / away * power;
    }
    double magnitude = Math.hypot(vx, vy);
    if (magnitude > maxPower) {
      vx *= maxPower / magnitude;
      vy *= maxPower / magnitude;
    }
    Logger.recordOutput("Drive/PositionHold/ErrorM", away);
    double f = robot.driverForwardHeadingRad();
    return new double[] {vx * Math.cos(f) + vy * Math.sin(f), vx * Math.sin(f) - vy * Math.cos(f)};
  }

  /** {@link #holdTranslation} for a scripted hold point: nothing near it, and back to it once pushed off. */
  private double[] holdPointTranslation(FieldPose pose) {
    double nowS = robot.clock.seconds();
    double away = Math.hypot(holdAnchorX - pose.xM, holdAnchorY - pose.yM);
    if (!holdPointReturning && away > HOLD_POINT_RETURN_M) {
      holdPointReturning = true;
      holdPointStuckSinceS = nowS;
    } else if (holdPointReturning && away < HOLD_POINT_DONE_M) {
      holdPointReturning = false;
    }
    Logger.recordOutput("Drive/PositionHold/Returning", holdPointReturning);
    if (!holdPointReturning) {
      Logger.recordOutput("Drive/PositionHold/ErrorM", away);
      return new double[] {0, 0};
    }
    if (Math.hypot(robot.lastVelocity[0], robot.lastVelocity[1]) > HOLD_POINT_MOVING_MPS) {
      holdPointStuckSinceS = nowS;
    }
    return holdTranslation(pose, HOLD_MIN_POWER + HOLD_POINT_BOOST_PER_S * (nowS - holdPointStuckSinceS));
  }

  private double[] slewed; // The drive power last sent while aiming, for slewWhileAiming
  private double slewS;

  private void updateDrive(boolean aiming, Aim aim, double lockRateRadPerSec, FieldPose pose,
      double turnRateRadPerSec) {
    // Slower while shooting, so the shot's lead for the robot's speed stays small and the aim keeps up
    double maxPower = aiming ? DriverConstants.AIM_DRIVE_MAX_POWER : 1.0;
    double[] translation = !isHolding() ? stickTranslation(maxPower)
        : holdPoint != null && driveOverride == null ? holdPointTranslation(pose)
        : rbHold ? rbHoldTranslation(pose)
        : holdTranslation(pose, HOLD_MIN_POWER);
    if (aiming && aim != null && !isHolding() && driveOverride == null && !robot.tuningMode) {
      translation = limitToShot(translation, aim, pose);
    } else {
      speedLimit.release();
    }
    // The drive runs before this loop's feed check, so lastTranslation is what was commanded as the feed started
    double nowS = robot.clock.seconds();
    translation = slewWhileAiming(aiming && !isHolding(), translation, nowS);
    boolean stickReleased = translation[0] == 0.0 && translation[1] == 0.0;
    if (isHolding()) {
      feedCommitUntilS = Double.NEGATIVE_INFINITY; // The hold keeps it still through the feed already
    }
    if (committedTranslation != null
        && (stickReleased || nowS - committedSinceS > FireConstants.FEED_COMMIT_MAX_S)) {
      feedCommitUntilS = Double.NEGATIVE_INFINITY;
    }
    if (aiming && nowS < feedCommitUntilS) {
      if (committedTranslation == null) {
        committedTranslation = lastTranslation;
        committedSinceS = nowS;
      }
      translation = committedTranslation;
    } else {
      committedTranslation = null;
    }
    lastTranslation = translation;
    Logger.recordOutput("Drive/FeedCommit", committedTranslation != null);
    double forward = translation[0];
    double right = translation[1];
    double forwardOffsetRad = robot.driverForwardHeadingRad();
    double driverHeadingRad = pose.headingRad - forwardOffsetRad;
    if (aiming && aim != null) { // Lines up even without a valid shot, so it's ready the moment one appears
      // Target and heading both less the offset, so the error is the same and the driving is driver relative
      robot.drive.driveHeadingLock(forward, right, aim.lockHeadingRad - forwardOffsetRad, lockRateRadPerSec,
          driverHeadingRad, turnRateRadPerSec);
      headingHold.clear();
    } else {
      double turn = sticksLocked ? turnOverride : MecanumDriveSubsystem.shapeTurnStick(robot.driver.right_stick_x);
      double holdRad = headingHold.update(turn != 0.0, forward != 0.0 || right != 0.0, pose.headingRad,
          turnRateRadPerSec, robot.clock.seconds());
      if (Double.isNaN(holdRad)) {
        robot.drive.drive(forward, right, turn, true, driverHeadingRad);
      } else {
        robot.drive.driveHeadingHold(forward, right, holdRad - forwardOffsetRad, driverHeadingRad, turnRateRadPerSec);
      }
    }
    Logger.recordOutput("Drive/HeadingHold/TargetRad", headingHold.getTargetRad());
  }

  /**
   * While aiming, the drive power changes no faster than {@link DriverConstants#AIM_STICK_SLEW_PER_S}: the shot leads
   * the ball by the robot's speed, about 30 degrees of heading per m/s from 1.2 m, and the ball leaves 0.3 s after the
   * decision. On 1 Dec a driver's stick moved the aimed heading between 25 and 93 degrees in four seconds, the lock
   * was within the shot's 4 degrees in 41% of loops and 20 s of RT on the move was ready for 0.2 s. Not aiming, the
   * stick is the power at once.
   */
  private double[] slewWhileAiming(boolean aiming, double[] translation, double nowS) {
    double rate = DriverConstants.AIM_STICK_SLEW_PER_S;
    double dtS = nowS - slewS;
    slewS = nowS;
    if (!aiming || rate <= 0 || slewed == null || !(dtS > 0) || dtS > 0.3) {
      slewed = translation; // Starts from what the wheels have now
      return translation;
    }
    // Down to the aiming speed at once: RT pressed at full speed otherwise kept the robot over it for more than a
    // second while the power eased down (1 Dec: up to 0.98 power and 0.84 m/s with RT held)
    double was = Math.hypot(slewed[0], slewed[1]);
    if (was > DriverConstants.AIM_DRIVE_MAX_POWER) {
      slewed = new double[] {slewed[0] * DriverConstants.AIM_DRIVE_MAX_POWER / was,
          slewed[1] * DriverConstants.AIM_DRIVE_MAX_POWER / was};
    }
    slewed = slew(slewed, translation, rate * dtS);
    Logger.recordOutput("Drive/AimSlewing", slewed != translation);
    return slewed;
  }

  /** {@code from} moved toward {@code to} by at most {@code maxStep}, along the straight line between them. */
  static double[] slew(double[] from, double[] to, double maxStep) {
    double dx = to[0] - from[0];
    double dy = to[1] - from[1];
    double d = Math.hypot(dx, dy);
    return d <= maxStep ? to : new double[] {from[0] + dx / d * maxStep, from[1] + dy / d * maxStep};
  }

  /**
   * The driver's {forward, right} power scaled down, keeping its direction, so the robot drives no faster than a speed
   * with a shot from here ({@link SotmSpeedLimit}). The power's speed, by the drive's top speeds, gives the speed asked
   * for; the scale then follows the measured speed to that limit, since low powers barely move the robot (the wheels'
   * friction, and the heading lock sharing the power) and scaling the power alone stopped it.
   */
  private double[] limitToShot(double[] translation, Aim aim, FieldPose pose) {
    double share = 1.0;
    double askedMps = 0.0;
    if (DriverConstants.AIM_SPEED_LIMIT_ON && (translation[0] != 0.0 || translation[1] != 0.0)) {
      double f = robot.driverForwardHeadingRad();
      double fieldX = translation[0] * Math.cos(f) + translation[1] * Math.sin(f);
      double fieldY = translation[0] * Math.sin(f) - translation[1] * Math.cos(f);
      double h = pose.headingRad;
      double ahead = (fieldX * Math.cos(h) + fieldY * Math.sin(h)) * DriverConstants.DRIVE_FORWARD_MPS_AT_FULL_POWER;
      double left = (-fieldX * Math.sin(h) + fieldY * Math.cos(h)) * DriverConstants.DRIVE_STRAFE_MPS_AT_FULL_POWER;
      double vx = ahead * Math.cos(h) - left * Math.sin(h);
      double vy = ahead * Math.sin(h) + left * Math.cos(h);
      askedMps = Math.hypot(vx, vy);
      double toCellX = robot.aimSelector.aimCellX - pose.xM;
      double toCellY = robot.aimSelector.aimCellY - pose.yM;
      double toCell = Math.hypot(toCellX, toCellY);
      if (toCell > 1e-6) {
        double ux = toCellX / toCell;
        double uy = toCellY / toCell;
        double mx = robot.lastVelocity[0];
        double my = robot.lastVelocity[1];
        share = SotmSpeedLimit.shareForStick(aim.backward, aim.shot.distanceToLipM, vx * ux + vy * uy,
            -vx * uy + vy * ux, mx * ux + my * uy, -mx * uy + my * ux, DriverConstants.AIM_SPEED_LIMIT_LOOKAHEAD_S,
            DriverConstants.AIM_SPEED_LIMIT_MARGIN, robot.closeMovingGateBypassed,
            DriverConstants.AIM_SPEED_LIMIT_MIN_MPS);
      }
    }
    double limitMps = share * askedMps;
    double scale = share >= 1.0 ? speedLimit.release()
        : speedLimit.update(robot.clock.seconds(), Math.hypot(translation[0], translation[1]), askedMps, limitMps,
            Math.hypot(robot.lastVelocity[0], robot.lastVelocity[1]), DriverConstants.AIM_SPEED_LIMIT_START_POWER,
            DriverConstants.AIM_SPEED_LIMIT_KP, DriverConstants.AIM_SPEED_LIMIT_KI);
    Logger.recordOutput("Drive/AimSpeedShare", share);
    Logger.recordOutput("Drive/AimSpeedLimitMps", share >= 1.0 ? -1.0 : limitMps);
    Logger.recordOutput("Drive/AimSpeedScale", scale);
    return scale >= 1.0 ? translation : new double[] {translation[0] * scale, translation[1] * scale};
  }

  /**
   * Drives with the Scoring Auto's powers. They are robot-frame (Pedro's), so they go to the field frame and then to
   * the driver frame the drive takes. While aiming the heading lock does the turning, as it does for the driver.
   * Straight to the drive: no stick curve, so Pedro's powers are the motors' powers.
   */
  private void driveAuto(boolean aiming, Aim aim, double lockRateRadPerSec, FieldPose pose, double[] velocity) {
    double[] powers = autoDriver.drive(pose, velocity); // {forward, left, counterclockwise}
    if (powers == null) { // Hold still: no aim turn either
      robot.drive.drive(0, 0, 0, true, pose.headingRad - robot.driverForwardHeadingRad());
      headingHold.clear();
      lastTranslation = new double[] {0, 0};
      Logger.recordOutput("Auto/DrivePowers", new double[] {0, 0, 0});
      return;
    }
    double f = robot.driverForwardHeadingRad();
    double[] translation = robotToDriverFrame(powers[0], powers[1], pose.headingRad, f);
    double magnitude = Math.hypot(translation[0], translation[1]);
    if (aiming && magnitude > DriverConstants.AIM_DRIVE_MAX_POWER) { // Slower while shooting, as for the driver
      translation[0] *= DriverConstants.AIM_DRIVE_MAX_POWER / magnitude;
      translation[1] *= DriverConstants.AIM_DRIVE_MAX_POWER / magnitude;
    }
    double forward = translation[0];
    double right = translation[1];
    double driverHeadingRad = pose.headingRad - f;
    if (aiming && aim != null) {
      robot.drive.driveHeadingLock(forward, right, aim.lockHeadingRad - f, lockRateRadPerSec, driverHeadingRad,
          velocity[2]);
    } else if (!Double.isNaN(autoHeadingRad)) {
      // Pedro's turn fades under the friction near its heading and stalls short of it, where the lock's least power
      // and stuck boost turn the robot
      robot.drive.driveHeadingLock(forward, right, autoHeadingRad - f, autoHeadingRateRadPerSec, driverHeadingRad,
          velocity[2]);
    } else {
      robot.drive.drive(forward, right, -powers[2], true, driverHeadingRad);
    }
    headingHold.clear();
    lastTranslation = new double[] {forward, right};
    Logger.recordOutput("Auto/DrivePowers", powers);
  }

  /**
   * A robot-frame translation {forward, left} as the driver-frame {forward, right} the field-centric drive takes,
   * for a robot at headingRad and a driver whose forward is driverForwardRad.
   */
  static double[] robotToDriverFrame(double forward, double left, double headingRad, double driverForwardRad) {
    double fieldX = forward * Math.cos(headingRad) - left * Math.sin(headingRad);
    double fieldY = forward * Math.sin(headingRad) + left * Math.cos(headingRad);
    return new double[] {fieldX * Math.cos(driverForwardRad) + fieldY * Math.sin(driverForwardRad),
        fieldX * Math.sin(driverForwardRad) - fieldY * Math.cos(driverForwardRad)};
  }
}
