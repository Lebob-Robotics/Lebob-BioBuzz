package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.hardware.GobildaMotor;
import org.firstinspires.ftc.teamcode.hardware.HardwareNames;
import org.psilynx.psikit.core.Logger;

import java.util.Arrays;

/**
 * Drivetrain subsystem for a four-motor mecanum base, with optional
 * field-centric driving using the Pinpoint's heading.
 */
@Configurable
public class MecanumDriveSubsystem extends SubsystemBase {
  // ---- Tuning ----------------------------------------------------------
  // Heading lock gains. The rotate sign is to be verified on the robot.
  // Picked in a simulation of the robot's turning fitted to TeleOp logs: turn rate settles 0.12 s after a power
  // change, 6.3 rad/s per unit turn power, and the power lands 60-120 ms after the heading it was worked out
  // from. With that delay a higher KP swung either side of a still target and KP 1 alone overshot; judging the
  // error HEADING_LATENCY_S ahead held a still target in the simulation.
  public static double HEADING_KP = 1.0;
  public static double HEADING_KD = 0.06; // On the error's rate, so it doesn't brake a turn that follows the target
  public static double HEADING_LATENCY_S = 0.08; // The error is judged this far ahead, where the power will act
  // Turn power for a target heading that moves: HEADING_KF as soon as it moves, plus HEADING_KV per rad/s. Measured
  // on 1 Dec turning on the spot after a target at 0.5, 1 and 2 rad/s (Heading Lock Tuning, three runs): the robot
  // followed at the target's rate on 0.175, 0.225 and 0.335 power, the same whatever KV was, which is 0.12 + 0.107
  // per rad/s. With KV alone no value fits: 0.20 trailed 4 deg at 0.5 rad/s and led 3 at 2; 0.30 led 4.4 at 1 and
  // 14 at 2. In TeleOp the lock trailed a moving aim and RT held on the move fed 6 balls in 46 s (28 Nov - 1 Dec)
  // In use at half the fixed part, with KV as it was and the fixed part coming in more gently: driving, the target's
  // rate comes from the robot's own measured speed, and the full fixed part coming in at 0.15 rad/s kicked each way
  // on its noise. On slow straight passes (1 Dec, six) this held within 4 deg the whole pass and trailed under 1 deg.
  // Half also leans less on the exact friction of the wheels and their pulleys, which wear and get replaced: what
  // the feedforward misses, P and I take up
  public static double HEADING_KV = 0.20;
  public static double HEADING_KF = 0.06;
  // HEADING_KF comes in over this target rate, so a still target's noise doesn't kick the robot either way
  public static double HEADING_KF_FULL_AT_RAD_S = 0.3;
  // Least turn power while off by more than HEADING_KS_ABOVE_RAD. Standing still, 0.10 didn't turn the robot
  // and 0.15 did; too little left it stuck outside the shot tolerance.
  public static double HEADING_KS = 0.16;
  // Larger, the lock stalled a few degrees short, always the same way, and standing shots missed: KP alone gives
  // about 0.035 at 2 degrees, under friction
  public static double HEADING_KS_ABOVE_RAD = Math.toRadians(1.0);
  // While the robot pushes at the least power and doesn't turn, that power grows at this rate, up to HEADING_KS
  // plus HEADING_KS_BOOST_MAX, and drops back once it turns. A least power that turned the robot one run left it
  // stuck the next, and at a slower rate the last few degrees still took a second standing
  public static double HEADING_KS_BOOST_PER_S = 0.8;
  // A lower cap left the robot stuck just outside the shot tolerance for seconds, wheels pushing, robot still, no
  // shot. The boost drops back to 0 as soon as the robot turns
  public static double HEADING_KS_BOOST_MAX = 0.25;
  // Turning slower than this counts as stuck. The robot can creep the last degrees at 10-15 deg/s, which a lower
  // value never counted as stuck, so it was slow to line up standing
  public static double HEADING_STUCK_RATE_RAD_S = Math.toRadians(15);
  public static double HEADING_MAX_ROTATE = 0.8;
  // With the wheels already rolling there is no friction to break: the gains above, picked standing, overshot and
  // the least power kicked back each time, so the turn rate swung around the target. So with the drive at or above
  // HEADING_MOVING_FULL_AT the turn power is scaled by HEADING_MOVING_SCALE and has no least power, blending in from
  // standing. At full stick the wheels saturate, and a lower scale left the aim trailing just outside the tolerance,
  // so the scale is back to 1 and only the least power is dropped.
  public static double HEADING_MOVING_SCALE = 1.0;
  public static double HEADING_MOVING_FULL_AT = 0.5;
  // Driving twists the robot, forward CCW and strafing right CW, enough that the lock sat off target and never
  // fired. The lock and hold add the turn that cancels it, CCW per unit forward and right power. A fit to logged
  // passes gives -0.13 and +0.30, but at 90% of that the robot sat off the other way: the fit's turn gain reads
  // low. Half lands between the two; the integral below takes the rest
  public static double TWIST_FF_FORWARD = -0.06;
  public static double TWIST_FF_RIGHT = 0.15;
  // Integral on the lock's error while the robot drives, for the twist the feedforward misses: nothing else in the
  // lock cancels a steady push (its least power and stuck boost are off while moving). Turn power per rad-second,
  // capped, built only within HEADING_KI_WITHIN_RAD and bled away while standing
  public static double HEADING_KI = 1.5;
  public static double HEADING_I_MAX = 0.12;
  public static double HEADING_KI_WITHIN_RAD = Math.toRadians(15);
  public static double HEADING_I_BLEED_S = 0.3;
  // While the heading lock turns, the drive gives way first, down to this share of the stick: at full stick
  // the shared scale-down left the lock 0.28 of the 0.48 it asked for, and the aim trailed by 15 degrees.
  public static double LOCK_MIN_TRANSLATION_SHARE = 0.4;
  // Off by more than this, the lock keeps turning the way it already was: right at 180 degrees the shorter
  // way flips with each reading, and the robot wiggled in place instead of turning.
  private static final double KEEP_TURN_DIRECTION_ABOVE_RAD = Math.toRadians(150);
  // Stick response. Inside STICK_DEADBAND the output is 0. Past it the output starts at STICK_MIN_POWER,
  // about where the wheels start to turn, and curves up to 1 by STICK_EXPONENT. Without the start power,
  // stick^2 stayed under the ~0.2-0.3 the wheels need until about half stick, then lurched.
  public static double STICK_EXPONENT = 2.0;
  public static double STICK_DEADBAND = 0.05;
  public static double STICK_MIN_POWER = 0.18;
  // The turn stick's deadband. With the drive stick pushed hard, the turn stick read 0.06-0.11 untouched,
  // which STICK_DEADBAND turned into STICK_MIN_POWER: with the wheels already rolling that spun the robot
  // while the driver went straight.
  public static double TURN_STICK_DEADBAND = 0.15;
  // Least turn power of the heading hold. 0: it only acts while the robot translates, when the wheels are
  // already rolling, and a least power there made it overshoot back and forth.
  public static double HEADING_HOLD_KS = 0.0;
  /**
   * Speed control needs every drive encoder counting the same way as its motor. DriveFL's counted
   * backward, which under speed control makes the wheel run away at full speed. Set true
   * once Drive Check shows all four encoders count forward when the robot drives forward.
   */
  private static final boolean DRIVE_USES_ENCODERS = false;

  private final GobildaMotor frontLeft;
  private final GobildaMotor frontRight;
  private final GobildaMotor backLeft;
  private final GobildaMotor backRight;

  // Last drive() call, kept for logging. Wheel powers are {FL, FR, BL, BR}.
  private double cmdForward;
  private double cmdRight;
  private double cmdRotate;
  private boolean fieldCentric;
  private double headingRadians;
  private final double[] wheelPowers = new double[4];

  // Heading lock state, kept for logging. drive() clears the active flag.
  private boolean headingLockActive;
  private boolean headingHoldActive;
  private double headingTargetRad;
  private double headingErrorRad;
  private boolean lockedLastCall;
  private double ksBoost; // Added to HEADING_KS while stuck
  private double headingIntegral; // Turn power, CCW, from HEADING_KI
  private double twistFf; // Turn power, CCW, added against the drive's twist this loop
  private double lastLockS;
  private final ElapsedTime clock = new ElapsedTime();

  public MecanumDriveSubsystem(HardwareMap hardwareMap) {
    // Set so that a positive power on every motor drives the robot forward.
    // With the left side forward and the right side reversed, a forward stick
    // spun the robot counterclockwise and a clockwise rotate drove it backward,
    // so the left side was inverted. DriveFL's encoder counts against its
    // motor, so it reads backward while the wheel drives forward.
    frontLeft = createDriveMotor(hardwareMap, HardwareNames.DRIVE_FRONT_LEFT, true);
    frontRight = createDriveMotor(hardwareMap, HardwareNames.DRIVE_FRONT_RIGHT, true);
    backLeft = createDriveMotor(hardwareMap, HardwareNames.DRIVE_BACK_LEFT, false);
    backRight = createDriveMotor(hardwareMap, HardwareNames.DRIVE_BACK_RIGHT, true);
  }

  private static GobildaMotor createDriveMotor(HardwareMap hardwareMap, String name, boolean reversed) {
    return DRIVE_USES_ENCODERS
        ? GobildaMotor.speedControlled(hardwareMap, name, reversed, false)
        : GobildaMotor.powerControlled(hardwareMap, name, reversed, false);
  }

  /**
   * Drives the robot given forward/right/rotate joystick components.
   *
   * @param forward        forward power, [-1, 1]
   * @param right          strafe-right power, [-1, 1]
   * @param rotate         clockwise rotation power, [-1, 1]
   * @param fieldCentric   if true, forward/right are relative to the field
   *                       instead of the robot
   * @param headingRadians the robot's current field heading; only used when
   *                       fieldCentric is true
   */
  public void drive(double forward, double right, double rotate, boolean fieldCentric, double headingRadians) {
    lockedLastCall = false;
    drive(forward, right, rotate, fieldCentric, headingRadians, false);
  }

  private void drive(double forward, double right, double rotate, boolean fieldCentric, double headingRadians,
      boolean turnFirst) {
    cmdForward = forward;
    cmdRight = right;
    cmdRotate = rotate;
    this.fieldCentric = fieldCentric;
    this.headingRadians = headingRadians;
    headingLockActive = false;
    headingHoldActive = false;

    if (fieldCentric) {
      double theta = Math.atan2(forward, right);
      double r = Math.hypot(right, forward);

      theta = AngleUnit.normalizeRadians(theta - headingRadians);

      forward = r * Math.sin(theta);
      right = r * Math.cos(theta);
    }

    // The lock and hold paths (turnFirst) cancel the drive's twist; drive() takes CW, so it goes in negated
    twistFf = turnFirst ? twistCompensation(forward, right) : 0.0;
    rotate -= twistFf;
    if (turnFirst) {
      mixTurnFirst(forward, right, rotate, LOCK_MIN_TRANSLATION_SHARE, wheelPowers);
    } else {
      mix(forward, right, rotate, wheelPowers);
    }
    for (int i = 0; i < wheelPowers.length; i++) {
      wheelPowers[i] *= GobildaMotor.MAX_OUTPUT; // Full stick reaches the motor cap on every wheel together, so the direction stays exact
    }

    frontLeft.setPower(wheelPowers[0]);
    frontRight.setPower(wheelPowers[1]);
    backLeft.setPower(wheelPowers[2]);
    backRight.setPower(wheelPowers[3]);
  }

  /**
   * Curves one stick axis: 0 inside the deadband, then from STICK_MIN_POWER up to 1, gentle at first.
   * Sign kept; 1 stays 1.
   */
  public static double shapeStick(double stick) {
    return shapeStick(stick, 1.0);
  }

  /** As above, but full stick gives maxPower. Just past the deadband is still STICK_MIN_POWER, so the robot moves. */
  public static double shapeStick(double stick, double maxPower) {
    return shapeStick(stick, maxPower, STICK_DEADBAND);
  }

  /** The stick {@link #shapeStick(double)} turns into this power: the curve run backward. 0 for no power. */
  public static double stickForPower(double power) {
    double p = Math.min(1.0, Math.abs(power));
    if (p < 1e-9) {
      return 0.0;
    }
    double past = p <= STICK_MIN_POWER ? 0.0 : Math.pow((p - STICK_MIN_POWER) / (1.0 - STICK_MIN_POWER), 1.0 / STICK_EXPONENT);
    return Math.copySign(Math.min(1.0, STICK_DEADBAND + 1e-6 + past * (1.0 - STICK_DEADBAND)), power);
  }

  /** As {@link #shapeStick(double)}, for the turn stick, with TURN_STICK_DEADBAND. */
  public static double shapeTurnStick(double stick) {
    return shapeStick(stick, 1.0, TURN_STICK_DEADBAND);
  }

  private static double shapeStick(double stick, double maxPower, double deadband) {
    double pushed = Math.min(1.0, Math.abs(stick));
    if (pushed <= deadband) {
      return 0.0;
    }
    double past = (pushed - deadband) / (1.0 - deadband); // 0 at the deadband, 1 at full stick
    double top = Math.max(STICK_MIN_POWER, maxPower);
    return Math.copySign(STICK_MIN_POWER + (top - STICK_MIN_POWER) * Math.pow(past, STICK_EXPONENT), stick);
  }

  /**
   * Curves the drive stick by how far it is pushed, not per axis, so the direction of travel stays the
   * one the stick points. Returns {forward, right}.
   */
  public static double[] shapeTranslation(double forward, double right) {
    return shapeTranslation(forward, right, 1.0);
  }

  /** As above, with full stick giving maxPower. */
  public static double[] shapeTranslation(double forward, double right, double maxPower) {
    double magnitude = Math.hypot(forward, right);
    if (magnitude < 1e-9) {
      return new double[] {0, 0};
    }
    double scale = shapeStick(Math.min(1.0, magnitude), maxPower) / magnitude;
    return new double[] {forward * scale, right * scale};
  }

  /**
   * Robot-centric mecanum mix (gm0), with the rollers forming an X seen from
   * above.
   *
   * @param forward forward power, [-1, 1]
   * @param right   strafe-right power, [-1, 1]
   * @param rotate  clockwise rotation power, [-1, 1]
   * @param out     receives the wheel powers {FL, FR, BL, BR}
   */
  static void mix(double forward, double right, double rotate, double[] out) {
    double frontLeftPower = forward + right + rotate;
    double frontRightPower = forward - right - rotate;
    double backLeftPower = forward - right + rotate;
    double backRightPower = forward + right - rotate;

    // Scale all wheels down together so no power exceeds 1 and the direction
    // of travel is preserved.
    double maxPower = Math.max(1.0,
        Math.max(Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower)),
            Math.max(Math.abs(backLeftPower), Math.abs(backRightPower))));

    out[0] = frontLeftPower / maxPower;
    out[1] = frontRightPower / maxPower;
    out[2] = backLeftPower / maxPower;
    out[3] = backRightPower / maxPower;
  }

  /**
   * As {@link #mix}, but past full power the translation is scaled down first, to no less than
   * minTranslationShare of itself, so the rotation keeps its power. Anything still over 1 is then scaled
   * down together.
   */
  static void mixTurnFirst(double forward, double right, double rotate, double minTranslationShare, double[] out) {
    double[] translation = {forward + right, forward - right, forward - right, forward + right};
    double[] turn = {rotate, -rotate, rotate, -rotate};
    double share = 1.0;
    for (int i = 0; i < 4; i++) {
      double t = translation[i];
      if (Math.abs(t) > 1e-12) {
        // Largest share s with |s * t + turn| <= 1
        double limit = ((t > 0 ? 1.0 : -1.0) - turn[i]) / t;
        share = Math.min(share, limit);
      }
    }
    share = Math.max(minTranslationShare, Math.min(1.0, share));
    mix(forward * share, right * share, rotate, out);
  }

  /**
   * Field-centric drive that turns to hold a target heading instead of taking
   * a rotate input. A PD loop on heading error; the sign is to be verified on
   * the robot.
   *
   * @param forward              forward power, [-1, 1], relative to the field
   * @param right                strafe-right power, [-1, 1], relative to the field
   * @param targetHeadingRad     desired field heading, CCW positive
   * @param currentHeadingRad    current field heading, CCW positive (Pinpoint)
   * @param headingRateRadPerSec current turn rate, CCW positive
   */
  public void driveHeadingLock(double forward, double right, double targetHeadingRad,
      double currentHeadingRad, double headingRateRadPerSec) {
    driveHeadingLock(forward, right, targetHeadingRad, 0.0, currentHeadingRad, headingRateRadPerSec);
  }

  /**
   * As above, for a target that moves.
   *
   * @param targetRateRadPerSec how fast the target heading is moving, CCW positive
   */
  public void driveHeadingLock(double forward, double right, double targetHeadingRad, double targetRateRadPerSec,
      double currentHeadingRad, double headingRateRadPerSec) {
    double error = keepTurnDirection(AngleUnit.normalizeRadians(targetHeadingRad - currentHeadingRad),
        lockedLastCall ? headingErrorRad : Double.NaN);
    double nowS = clock.seconds();
    double dtS = nowS - lastLockS;
    lastLockS = nowS;
    ksBoost = lockedLastCall ? stuckBoost(ksBoost, error, headingRateRadPerSec, dtS) : 0.0;
    double translation = Math.hypot(forward, right);
    headingIntegral = lockedLastCall ? lockIntegral(headingIntegral, error, dtS, movingShare(translation)) : 0.0;
    double ccw = headingLockTurnWhileDriving(error, targetRateRadPerSec, headingRateRadPerSec, HEADING_KS + ksBoost,
        translation) + headingIntegral;

    // drive()'s rotate is clockwise positive, the opposite of heading.
    drive(forward, right, -ccw, true, currentHeadingRad, true);

    // Set after drive(), which clears the flag.
    lockedLastCall = true;
    headingLockActive = true;
    headingTargetRad = targetHeadingRad;
    headingErrorRad = error;
  }

  /**
   * Field-centric drive that holds a still heading while translating: the heading lock's PD without its least
   * power or stuck boost (HEADING_HOLD_KS).
   */
  public void driveHeadingHold(double forward, double right, double targetHeadingRad, double currentHeadingRad,
      double headingRateRadPerSec) {
    double error = AngleUnit.normalizeRadians(targetHeadingRad - currentHeadingRad);
    double ccw = headingLockTurn(error, 0.0, headingRateRadPerSec, HEADING_HOLD_KS);
    lockedLastCall = false;
    drive(forward, right, -ccw, true, currentHeadingRad, true);
    headingHoldActive = true;
    headingTargetRad = targetHeadingRad;
    headingErrorRad = error;
  }

  /**
   * The error to turn by, given the shorter-way error now and the one used last loop (NaN if none): near
   * 180 degrees off it stays on the same side as last loop, so the robot keeps turning one way.
   */
  static double keepTurnDirection(double errorRad, double lastErrorRad) {
    if (Double.isNaN(lastErrorRad) || Math.abs(lastErrorRad) < KEEP_TURN_DIRECTION_ABOVE_RAD
        || Math.signum(errorRad) == Math.signum(lastErrorRad)) {
      return errorRad;
    }
    double otherWay = errorRad - Math.copySign(2 * Math.PI, errorRad);
    return Math.abs(otherWay) < KEEP_TURN_DIRECTION_ABOVE_RAD + Math.PI / 2 ? otherWay : errorRad;
  }

  /**
   * The next loop's extra least turn power: grows while off by more than HEADING_KS_ABOVE_RAD and not turning,
   * otherwise 0. A long loop counts as at most 0.1 s, so a pause doesn't add a big step.
   */
  /** 0 standing, 1 with the drive at or above HEADING_MOVING_FULL_AT. */
  static double movingShare(double translationPower) {
    return Math.min(1.0, Math.abs(translationPower) / HEADING_MOVING_FULL_AT);
  }

  /**
   * One step of the lock's integral (turn power, CCW): builds with the error while moving, by the moving share,
   * within HEADING_KI_WITHIN_RAD; bleeds toward 0 by the standing share; capped at HEADING_I_MAX.
   */
  static double lockIntegral(double integral, double errorRad, double dtS, double moving) {
    double dt = Math.max(0.0, Math.min(0.1, dtS));
    if (Math.abs(errorRad) <= HEADING_KI_WITHIN_RAD) {
      integral += HEADING_KI * errorRad * dt * moving;
    }
    if (HEADING_I_BLEED_S > 0) {
      integral *= Math.exp(-dt * (1 - moving) / HEADING_I_BLEED_S);
    }
    return Math.max(-HEADING_I_MAX, Math.min(HEADING_I_MAX, integral));
  }

  /** Turn power, CCW, that cancels the twist driving at these robot-frame powers gives. */
  static double twistCompensation(double forward, double right) {
    return TWIST_FF_FORWARD * forward + TWIST_FF_RIGHT * right;
  }

  static double stuckBoost(double boost, double errorRad, double headingRateRadPerSec, double dtS) {
    if (Math.abs(errorRad) <= HEADING_KS_ABOVE_RAD || Math.abs(headingRateRadPerSec) > HEADING_STUCK_RATE_RAD_S) {
      return 0.0;
    }
    double dt = Math.max(0.0, Math.min(0.1, dtS));
    return Math.min(HEADING_KS_BOOST_MAX, boost + HEADING_KS_BOOST_PER_S * dt);
  }

  /** As {@link #headingLockTurn}, scaled down and without the least power as the drive power rises. */
  static double headingLockTurnWhileDriving(double errorRad, double targetRateRadPerSec, double headingRateRadPerSec,
      double ks, double translationPower) {
    double moving = movingShare(translationPower);
    return headingLockTurn(errorRad, targetRateRadPerSec, headingRateRadPerSec, ks * (1 - moving))
        * (1 - moving * (1 - HEADING_MOVING_SCALE));
  }

  /** Heading lock turn power, CCW positive, clamped to HEADING_MAX_ROTATE. */
  static double headingLockTurn(double errorRad, double targetRateRadPerSec, double headingRateRadPerSec) {
    return headingLockTurn(errorRad, targetRateRadPerSec, headingRateRadPerSec, HEADING_KS);
  }

  /** As above, with the given least turn power. */
  static double headingLockTurn(double errorRad, double targetRateRadPerSec, double headingRateRadPerSec,
      double ks) {
    double closingRate = targetRateRadPerSec - headingRateRadPerSec;
    double predictedErrorRad = errorRad + closingRate * HEADING_LATENCY_S;
    double ccw = HEADING_KP * predictedErrorRad + HEADING_KV * targetRateRadPerSec
        + HEADING_KF * Math.tanh(targetRateRadPerSec / HEADING_KF_FULL_AT_RAD_S) + HEADING_KD * closingRate;
    if (Math.abs(predictedErrorRad) > HEADING_KS_ABOVE_RAD && Math.abs(ccw) < ks
        && Math.signum(ccw) == Math.signum(predictedErrorRad)) {
      ccw = Math.copySign(ks, predictedErrorRad);
    }
    return Math.max(-HEADING_MAX_ROTATE, Math.min(HEADING_MAX_ROTATE, ccw));
  }

  @Override
  public void periodic() {
    Logger.recordOutput("Drive/Cmd/Forward", cmdForward);
    Logger.recordOutput("Drive/Cmd/Right", cmdRight);
    Logger.recordOutput("Drive/Cmd/Rotate", cmdRotate);
    Logger.recordOutput("Drive/FieldCentric", fieldCentric);
    Logger.recordOutput("Drive/HeadingRad", headingRadians);
    Logger.recordOutput("Drive/HeadingLock/Active", headingLockActive);
    Logger.recordOutput("Drive/HeadingHold/Active", headingHoldActive);
    Logger.recordOutput("Drive/HeadingLock/TargetRad", headingTargetRad);
    Logger.recordOutput("Drive/HeadingLock/ErrorRad", headingErrorRad);
    Logger.recordOutput("Drive/HeadingLock/KsBoost", ksBoost);
    Logger.recordOutput("Drive/HeadingLock/Integral", headingIntegral);
    Logger.recordOutput("Drive/HeadingLock/TwistFf", twistFf);
    Logger.recordOutput("Drive/WheelPowers", wheelPowers.clone());
  }

  /** Brakes the wheels at zero power instead of letting them roll (scripted passes); off by default. */
  public void setBrake(boolean on) {
    frontLeft.setBrake(on);
    frontRight.setBrake(on);
    backLeft.setBrake(on);
    backRight.setBrake(on);
  }

  /** The wheels brake at zero power. */
  public boolean isBrake() {
    return frontLeft.isBrake();
  }

  /** Cuts power to all four wheels. */
  public void stop() {
    lockedLastCall = false;
    Arrays.fill(wheelPowers, 0.0);
    frontLeft.stop();
    frontRight.stop();
    backLeft.stop();
    backRight.stop();
  }
}
