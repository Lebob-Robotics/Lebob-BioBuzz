package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.hardware.GobildaMotor;
import org.psilynx.psikit.core.Logger;

import java.util.Arrays;
import org.firstinspires.ftc.teamcode.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.control.MotorReversalGuard;

/**
 * Controls the two side-by-side shooter flywheels. Feeding balls into them is
 * done by {@link FeederSubsystem} and {@link IndexerSubsystem}.
 *
 * <ul>
 * <li>{@link ShooterState#IDLE} holds IDLE_RPM, so the wheels are part way to shooting speed.
 * Teleop drops back to it whenever nothing else is asked for, so it starts once the OpMode runs.</li>
 * <li>{@link ShooterState#SHOOT} spins them at the fastest allowed speed.</li>
 * <li>{@link ShooterState#EJECT} runs them backward.</li>
 * <li>{@link ShooterState#AIM} holds {@link #setTargetRpm(double)} in closed loop.</li>
 * <li>{@link ShooterState#STOP} stops them (the initial state, so they stay off during INIT).</li>
 * </ul>
 *
 * <p>Both motors always use the hub's speed control, and {@link GobildaMotor} caps them at
 * MAX_OUTPUT of full speed, so every state above is capped too.
 *
 * <p>{@link ShooterStallGuard} cuts both motors if either stalls, in any running state. Under speed
 * control a stalled wheel gets full power just as it would open loop, so the guard is still needed.
 * A trip drops the motors to open loop at zero power, since speed control's zero is a hold-zero
 * setpoint, not off. Once tripped the shooter stays off until the driver selects
 * {@link ShooterState#STOP}, and the next power or velocity write restores speed control.
 */
@Configurable
public class ShooterSubsystem extends SubsystemBase {
  private double maxMeasuredRpm = Double.NaN;
  private double batteryVolts = Double.NaN;
  private double holdVolts = Double.NaN; // Smoothed, for the hold add
  // ---- Tuning ----------------------------------------------------------
  // Flywheel velocity PIDF for AIM, in SDK units. NaN takes the SDK default at startup, so Panels
  // shows the values actually in use. Edits apply on the next loop.
  public static double VELOCITY_P = Double.NaN;
  public static double VELOCITY_I = Double.NaN;
  public static double VELOCITY_D = Double.NaN;
  // 12.9 (the SDK default) held the new flywheels 37-75 rpm under every target from 3000 to 4000 rpm
  public static double VELOCITY_F = 13.11;
  /**
   * The speed command leads a moving target (driving toward or away from the Cell) by its rate times this,
   * making up for the wheels' lag behind the command so they are at the target itself.
   */
  public static double LEAD_S = 0.1; // The lag behind 300-600 RPM/s ramps at P 150
  public static double IDLE_RPM = 2500; // Middle of the shot table, so any aimed shot is a short spin-up away
  // Further below the target than this, AIM spins the wheels up at full power open loop. Back within HANDBACK_RPM
  // of it, after being further than this either way, the hub's speed control starts afresh. Spinning up under speed
  // control wound up the hub's integral, and the wheels then ran fast for so long that no shot was ever ready
  public static double OPEN_LOOP_BELOW_RPM = 400;
  public static double HANDBACK_RPM = 150;
  // The wheels hold under the speed sent to them, further the lower the battery, and the hub's integral doesn't
  // close it (still 15-55 rpm under after 25 s on one target). So AIM sends the command plus this much. Measured
  // with F 13.11 on the flywheels fitted 1 Dec: 20 rpm under at 13.4 V, the same from 3000 to 4000 rpm; 62 under at
  // 11.6 V with F 12.9 (F is worth 5 rpm of that). The wheels before them fell 20 rpm per volt from 12 V to 10 V
  // (TeleOp, 16:30 on 1 Dec). 0 for both turns it off
  public static double HOLD_UNDER_RPM = 20;
  public static double HOLD_UNDER_RPM_PER_VOLT = 20;
  static final double HOLD_UNDER_AT_VOLTS = 13.4;
  static final double HOLD_ADD_MAX_RPM = 120;
  // Share of each new battery sample taken: one every 0.1 s, so about 0.3 s to follow a sag
  static final double HOLD_VOLTS_FILTER = 0.3;
  // Above this battery voltage that spin-up's power is cut to what this voltage gives at full power; 0 (off) is full
  // power always. Off: it was added on 1 Dec for volley balls going long on a fresh battery, but a volley's 300-450 RPM
  // dips never reach the open loop spin-up (the 08:16 run stayed in speed control throughout), so it changed nothing
  // there and only slowed the first spin-up. 11 was the value tried
  public static double SPIN_UP_FULL_POWER_VOLTS = 0;
  private static final double SHOOTER_VELOCITY = 4000;
  /**
   * Every flywheel speed in the code (the shot table, the tuning files, the log) is in the rpm of the flywheels the
   * table was fitted for. The ones fitted on 1 Dec throw a ball faster at the same rpm, so they turn this much
   * slower for the same speed asked, and their reading is scaled back up by it. Shot Tuning's first 34 balls on them
   * (session 20261201_202058, logged in their own rpm) went long at the table's angle on all three spots (1.0, 1.3
   * and 1.56 m), and tools/shots/fit-shots.js put their ball speed at 1.07-1.08 times the table's against 1.01 for
   * the wheels before, at the same launch offset. 1 is the old wheels
   */
  public static double TABLE_RPM_PER_WHEEL_RPM = 1.065;
  /** Motor encoder ticks per motor revolution (goBILDA 5203 6000 RPM). */
  private static final double MOTOR_TICKS_PER_REV = 28.0; // TODO verify
  /** Motor revolutions per flywheel revolution: 23 tooth wheel pulley over 33 tooth motor pulley (CAD). */
  private static final double MOTOR_REVS_PER_WHEEL_REV = 23.0 / 33.0;
  /**
   * Target changes smaller than this (RPM) are not re-sent to the motors. Re-sending the few-RPM wobble a
   * standing aim has every loop kept the wheels low, where a held target settles on it.
   */
  private static final double TARGET_RESEND_RPM = 20.0;
  /** Current and velocity are separate hub reads, so sample them this often. */
  private static final double STALL_SAMPLE_PERIOD_S = 0.1;

  // ---- Hardware --------------------------------------------------------
  private final GobildaMotor shooterRight;
  private final GobildaMotor shooterLeft;

  public enum ShooterState {
    STOP, IDLE, SHOOT, EJECT, AIM
  }

  private ShooterState shooterState;
  private ShooterState requestedState = ShooterState.STOP;
  private final MotorReversalGuard reversal = new MotorReversalGuard(0.5, 0.75, 100);
  private double reversalScale = 0;

  // Flywheel RPM that AIM holds.
  private double targetRpm = 0.0;
  // Speed AIM sends: the target led by its rate
  private double commandRpm = 0.0;
  // Last target actually sent, so slow drifts below TARGET_RESEND_RPM still go out.
  private double sentRpm = Double.NaN;
  private SpinMode spinMode = SpinMode.SPEED;
  private double spinOpenLoopBelowRpm = Double.NaN; // NaN: OPEN_LOOP_BELOW_RPM
  private double spinHandbackRpm = Double.NaN; // NaN: HANDBACK_RPM

  /** How AIM drives the wheels: the hub's speed control, or out of it while far from the target. */
  enum SpinMode {
    SPEED, SPIN_UP, FAR_ABOVE
  }
  private ShooterState previousShooterState = ShooterState.STOP;
  // Last PIDF sent to the motors, {p, i, d, f}.
  private final double[] sentPidf = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

  // ---- Stall protection ------------------------------------------------
  private final ShooterStallGuard stallGuard = new ShooterStallGuard();
  private final ElapsedTime clock = new ElapsedTime();
  private double lastStallSampleS = Double.NEGATIVE_INFINITY;
  private double leftAmps;
  private double rightAmps;

  public ShooterSubsystem(HardwareMap hardwareMap) {
    shooterRight = GobildaMotor.speedControlled(hardwareMap, HardwareNames.SHOOTER_RIGHT, false, false);
    // Side-by-side wheels spin opposite ways, so one is reversed. Direction is
    // to be verified on the robot.
    shooterLeft = GobildaMotor.speedControlled(hardwareMap, HardwareNames.SHOOTER_LEFT, true, false);

    PIDFCoefficients sdk = shooterRight.getVelocityPidf();
    if (Double.isNaN(VELOCITY_P)) {
      // A lower P barely brakes wheels running fast, so they were slow to coast down to a lower target and held
      // aimed shots back, and ran fast following a falling target while driving at the Cell; 250 began to
      // oscillate.
      VELOCITY_P = 150.0;
    }
    if (Double.isNaN(VELOCITY_I)) {
      VELOCITY_I = 1.0; // Higher winds up during a ball's dip and overshoots ~200 RPM for a second after
    }
    if (Double.isNaN(VELOCITY_D)) {
      VELOCITY_D = sdk.d;
    }
    if (Double.isNaN(VELOCITY_F)) {
      // Feedforward so the I term doesn't have to hold the speed. 32767 / max velocity (13.8) settled
      // 7% fast and drifted back slowly, so scaled down to match.
      VELOCITY_F = 12.9;
    }
    applyVelocityPidf();

    setShooterState(ShooterState.STOP);
  }

  private void doShooterState() {
    if (previousShooterState == shooterState && reversalScale >= 1) {
      return;
    }

    switch (shooterState) {
      case STOP:
        setShooterPower(0.0);
        break;
      case IDLE:
        setShooterRpm(IDLE_RPM);
        break;
      case SHOOT:
        setShooterPower(1.0); // Capped to MAX_OUTPUT of full speed by GobildaMotor
        break;
      case EJECT:
        setShooterPower(-1.0);
        break;
      case AIM:
        spinMode = SpinMode.SPEED;
        setShooterRpm(sendRpm());
        break;
    }
  }

  /** The next spin mode for a wheel speed errorRpm off the target (positive when fast). */
  static SpinMode nextSpinMode(SpinMode mode, double errorRpm) {
    return nextSpinMode(mode, errorRpm, OPEN_LOOP_BELOW_RPM, HANDBACK_RPM);
  }

  /** As above, with these thresholds in place of OPEN_LOOP_BELOW_RPM and HANDBACK_RPM. */
  static SpinMode nextSpinMode(SpinMode mode, double errorRpm, double openLoopBelowRpm, double handbackRpm) {
    if (errorRpm < -openLoopBelowRpm) {
      return SpinMode.SPIN_UP;
    }
    if (mode == SpinMode.SPEED) {
      return errorRpm > openLoopBelowRpm ? SpinMode.FAR_ABOVE : SpinMode.SPEED;
    }
    return Math.abs(errorRpm) < handbackRpm ? SpinMode.SPEED : errorRpm > 0 ? SpinMode.FAR_ABOVE : mode;
  }

  /**
   * Thresholds for full-power spin-up in place of OPEN_LOOP_BELOW_RPM and HANDBACK_RPM, from now on; NaN for those.
   * Lebot Teleop's RB volley recovery between balls.
   */
  public void setSpinThresholds(double openLoopBelowRpm, double handbackRpm) {
    spinOpenLoopBelowRpm = openLoopBelowRpm;
    spinHandbackRpm = handbackRpm;
  }

  /** The battery's latest reading, for the spin-up's power; NaN (full power) until there is one. */
  public void setBatteryVolts(double volts) {
    batteryVolts = volts;
    if (volts > 6) { // A missing or zero reading keeps the last one
      holdVolts = Double.isNaN(holdVolts) ? volts : holdVolts + HOLD_VOLTS_FILTER * (volts - holdVolts);
    }
  }

  /** Added to the speed sent in AIM so the wheels hold the command itself at this battery voltage. */
  static double holdAddRpm(double volts, double underRpm, double underRpmPerVolt) {
    double add = underRpm + (Double.isNaN(volts) ? 0 : underRpmPerVolt * (HOLD_UNDER_AT_VOLTS - volts));
    return Math.max(0, Math.min(HOLD_ADD_MAX_RPM, add));
  }

  /** What AIM sends for the command: it plus the hold add, no faster than the motors go. */
  private double sendRpm() {
    return Math.min(getMaxRpm(), commandRpm + holdAddRpm(holdVolts, HOLD_UNDER_RPM, HOLD_UNDER_RPM_PER_VOLT));
  }

  /** Spin-up power for this battery: full at fullPowerVolts or under, less above it so the motors see the same. */
  static double spinUpPower(double batteryVolts, double fullPowerVolts) {
    if (!(fullPowerVolts > 0) || !(batteryVolts > fullPowerVolts)) { // Also a missing reading
      return 1.0;
    }
    return fullPowerVolts / batteryVolts;
  }

  /** In AIM: full power while far below the target, and speed control started afresh on getting back near it. */
  private void updateSpinMode() {
    if (shooterState != ShooterState.AIM || stallGuard.isTripped() || reversalScale < 1) {
      spinMode = SpinMode.SPEED;
      return;
    }
    SpinMode next = nextSpinMode(spinMode, getRpm() - commandRpm,
        Double.isNaN(spinOpenLoopBelowRpm) ? OPEN_LOOP_BELOW_RPM : spinOpenLoopBelowRpm,
        Double.isNaN(spinHandbackRpm) ? HANDBACK_RPM : spinHandbackRpm);
    if (next == SpinMode.SPIN_UP) {
      double power = spinUpPower(batteryVolts, SPIN_UP_FULL_POWER_VOLTS);
      shooterRight.setOpenLoopPower(power);
      shooterLeft.setOpenLoopPower(power);
    } else if (next == SpinMode.FAR_ABOVE && spinMode == SpinMode.SPIN_UP) {
      setShooterRpm(sendRpm()); // Overshot: speed control brakes it; restarted once near the target
    } else if (next == SpinMode.SPEED && spinMode != SpinMode.SPEED) {
      shooterRight.restartSpeedControl();
      shooterLeft.restartSpeedControl();
      setShooterRpm(sendRpm());
    }
    spinMode = next;
    Logger.recordOutput("Shooter/SpinUpPower", spinUpPower(batteryVolts, SPIN_UP_FULL_POWER_VOLTS));
  }

  public void setShooterState(ShooterState newShooterState) {
    if (newShooterState == ShooterState.STOP && stallGuard.isTripped()) {
      stallGuard.rearm();
    }
    requestedState = newShooterState;
    int direction = newShooterState == ShooterState.STOP ? 0
        : newShooterState == ShooterState.EJECT ? -1 : 1;
    double previousScale = reversalScale;
    reversalScale = reversal.update(direction, clock.seconds(), Math.max(getRpmLeft(), getRpmRight()));
    previousShooterState = previousScale < 1 ? null : shooterState;
    shooterState = reversalScale == 0 ? ShooterState.STOP : newShooterState;
    doShooterState();
  }

  public ShooterState getShooterState() {
    return shooterState;
  }

  /**
   * Sets the flywheel RPM held in {@link ShooterState#AIM}. Applies immediately
   * if already aiming; otherwise it takes effect on entering AIM.
   */
  public void setTargetRpm(double rpm) {
    setTargetRpm(rpm, 0.0);
  }

  /** As {@link #setTargetRpm(double)}, for a target changing at rpmPerSec: the command leads it by LEAD_S. */
  public void setTargetRpm(double rpm, double rpmPerSec) {
    double max = getMaxRpm();
    rpm = Math.max(0.0, Math.min(max, rpm)); // So atSpeed() compares against a speed the motors can reach
    targetRpm = rpm;
    commandRpm = Math.max(0.0, Math.min(max, rpm + rpmPerSec * LEAD_S));
    // doShooterState ignores unchanged states, so re-send the velocity here.
    if (shooterState == ShooterState.AIM && spinMode != SpinMode.SPIN_UP
        && !(Math.abs(sendRpm() - sentRpm) <= TARGET_RESEND_RPM)) {
      setShooterRpm(sendRpm());
    }
  }

  public double getTargetRpm() {
    return targetRpm;
  }

  /** Fastest flywheel RPM allowed: MAX_OUTPUT of full speed. */
  public double getMaxRpm() {
    return ticksPerSecToRpm(shooterRight.getMaxVelocity());
  }

  /** Average flywheel speed of both wheels, in RPM. */
  public double getRpm() {
    return (getRpmLeft() + getRpmRight()) / 2.0;
  }

  /** Faster wheel's magnitude from the latest periodic sample, for loading coast-down safety. */
  public double getMaxMeasuredRpm() { return maxMeasuredRpm; }

  /**
   * True only in AIM, when the mean of the two wheels is between belowRpm under and aboveRpm over the target.
   * The mean steps by half as much as one wheel's reading.
   */
  public boolean meanRpmWithin(double belowRpm, double aboveRpm) {
    double error = getRpm() - targetRpm;
    return shooterState == ShooterState.AIM && error >= -belowRpm && error <= aboveRpm;
  }

  /** True only in AIM, when each wheel is within toleranceRpm of the target. */
  public boolean atSpeed(double toleranceRpm) {
    return shooterState == ShooterState.AIM
        && Math.abs(getRpmLeft() - targetRpm) <= toleranceRpm
        && Math.abs(getRpmRight() - targetRpm) <= toleranceRpm;
  }

  private double getRpmLeft() {
    return ticksPerSecToRpm(Math.abs(shooterLeft.getVelocity()));
  }

  private double getRpmRight() {
    return ticksPerSecToRpm(Math.abs(shooterRight.getVelocity()));
  }

  private static double ticksPerSecToRpm(double ticksPerSec) {
    return ticksPerSec / MOTOR_TICKS_PER_REV / MOTOR_REVS_PER_WHEEL_REV * 60.0 * TABLE_RPM_PER_WHEEL_RPM;
  }

  private static double rpmToTicksPerSec(double rpm) {
    return rpm / TABLE_RPM_PER_WHEEL_RPM * MOTOR_REVS_PER_WHEEL_REV * MOTOR_TICKS_PER_REV / 60.0;
  }

  public boolean isAtSpeed() {
    double minSpeed = SHOOTER_VELOCITY;
    return Math.abs(shooterRight.getVelocity()) >= minSpeed
        && Math.abs(shooterLeft.getVelocity()) >= minSpeed;
  }

  /** True while the stall guard is holding the shooter off. */
  public boolean isStalled() {
    return stallGuard.isTripped();
  }

  /** Last current reads of the two flywheel motors, A (0 while stopped). */
  public double getLeftAmps() { return leftAmps; }

  public double getRightAmps() { return rightAmps; }

  /** Stall guard state for telemetry. */
  public String getStallStatus() {
    if (stallGuard.isLockedOut()) {
      return "STALLED, off until restart: check belts and pulleys";
    }
    if (stallGuard.isTripped()) {
      return String.format("STALLED (%d/%d), check belts, X to reset",
          stallGuard.getTrips(), ShooterStallGuard.MAX_TRIPS);
    }
    return "ok";
  }

  /** Samples both motors and cuts them if either stalls. See {@link ShooterStallGuard}. */
  private void checkStall() {
    double now = clock.seconds();
    if (now - lastStallSampleS < STALL_SAMPLE_PERIOD_S) {
      return;
    }
    lastStallSampleS = now;

    boolean powered = shooterState != ShooterState.STOP;
    double leftVelocity = shooterLeft.getVelocity();
    double rightVelocity = shooterRight.getVelocity();
    leftAmps = powered ? shooterLeft.getCurrentAmps() : 0.0;
    rightAmps = powered ? shooterRight.getCurrentAmps() : 0.0;
    boolean wasTripped = stallGuard.isTripped();
    if (stallGuard.update(now, powered, leftAmps, leftVelocity, rightAmps, rightVelocity) && !wasTripped) {
      cutShooter();
      RobotLog.ee("BioBuzz", "shooter stalled, trip %d/%d: L %.1f A %.0f ticks/s, R %.1f A %.0f ticks/s",
          stallGuard.getTrips(), ShooterStallGuard.MAX_TRIPS,
          leftAmps, leftVelocity, rightAmps, rightVelocity);
    }
  }

  /** Sends the PIDF to both motors if Panels changed it. */
  private void applyVelocityPidf() {
    double[] pidf = {VELOCITY_P, VELOCITY_I, VELOCITY_D, VELOCITY_F};
    if (Arrays.equals(pidf, sentPidf)) {
      return;
    }
    shooterRight.setVelocityPidf(pidf[0], pidf[1], pidf[2], pidf[3]);
    shooterLeft.setVelocityPidf(pidf[0], pidf[1], pidf[2], pidf[3]);
    System.arraycopy(pidf, 0, sentPidf, 0, 4);
  }

  @Override
  public void periodic() {
    applyVelocityPidf();
    checkStall();
    setShooterState(requestedState);
    updateSpinMode();

    Logger.recordOutput("Shooter/State", shooterState);
    Logger.recordOutput("Shooter/VelocityLeft", shooterLeft.getVelocity());
    Logger.recordOutput("Shooter/VelocityRight", shooterRight.getVelocity());
    Logger.recordOutput("Shooter/AtSpeed", isAtSpeed());
    Logger.recordOutput("Shooter/AtSpeedThreshold", SHOOTER_VELOCITY);
    Logger.recordOutput("Shooter/TargetRpm", targetRpm);
    Logger.recordOutput("Shooter/CommandRpm", commandRpm);
    Logger.recordOutput("Shooter/HoldAddRpm", holdAddRpm(holdVolts, HOLD_UNDER_RPM, HOLD_UNDER_RPM_PER_VOLT));
    Logger.recordOutput("Shooter/SpinMode", spinMode.name());
    double leftRpm = getRpmLeft(), rightRpm = getRpmRight();
    maxMeasuredRpm = Math.max(leftRpm, rightRpm);
    Logger.recordOutput("Shooter/Rpm", (leftRpm + rightRpm) / 2);
    Logger.recordOutput("Shooter/RpmLeft", leftRpm);
    Logger.recordOutput("Shooter/RpmRight", rightRpm);
    Logger.recordOutput("Shooter/MaxRpm", getMaxRpm());
    Logger.recordOutput("Shooter/CommandedPower", shooterRight.getCommandedPower());
    Logger.recordOutput("Shooter/VelocityPidf", sentPidf.clone());
    Logger.recordOutput("Shooter/StallGuard/Tripped", stallGuard.isTripped());
    Logger.recordOutput("Shooter/StallGuard/Trips", stallGuard.getTrips());
    Logger.recordOutput("Shooter/StallGuard/LeftAmps", leftAmps);
    Logger.recordOutput("Shooter/StallGuard/RightAmps", rightAmps);
  }

  // Every shooter motor write goes through these two, so a stall trip cannot be overridden.
  private void setShooterPower(double power) {
    if (stallGuard.isTripped()) {
      cutShooter(); // A plain zero would restore speed control
      return;
    }
    sentRpm = Double.NaN;
    if (power == 0 || reversalScale == 0) {
      cutShooter();
      return;
    }
    shooterRight.setPower(power * reversalScale);
    shooterLeft.setPower(power * reversalScale);
  }

  // Open-loop zero on both motors. Speed control's zero is a hold-zero setpoint, not off.
  private void cutShooter() {
    sentRpm = Double.NaN; // So the next AIM target is re-sent
    shooterRight.cut();
    shooterLeft.cut();
  }

  private void setShooterRpm(double rpm) {
    if (stallGuard.isTripped()) {
      cutShooter();
      return;
    }
    sentRpm = rpm;
    double ticksPerSec = rpmToTicksPerSec(rpm * reversalScale);
    shooterRight.setVelocity(ticksPerSec);
    shooterLeft.setVelocity(ticksPerSec);
  }
}
