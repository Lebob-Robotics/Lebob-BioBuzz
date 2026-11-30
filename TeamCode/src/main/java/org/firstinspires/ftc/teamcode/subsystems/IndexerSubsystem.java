package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.hardware.CrServo;
import org.firstinspires.ftc.teamcode.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.OptionalHardware;
import org.psilynx.psikit.core.Logger;

/**
 * Controls two independent indexer stages. IndexerServoL on Expansion Hub port 0 and IndexerServo3 on Control Hub
 * port 5 drive the upstream rollers together; IndexerServoR on Control Hub port 0 drives the last roller.
 * Loading advances the last roller gently against the backward-held feeder until capacity.
 * Between shot feeds the upstream stage keeps indexing while the last roller holds still.
 */
public class IndexerSubsystem extends StatePowerSubsystem<IndexerSubsystem.IndexerState> {
  // ---- Tuning ----------------------------------------------------------
  private static final double FEED_POWER = 1.0;
  private static final double EJECT_POWER = 1.0;
  private static final double LAST_ROLLER_LOAD_POWER = 0.30;
  /** IndexerServo3's direction: in the Servo Direction Test, + (not reversed) pulls the balls in. */
  private static final boolean SERVO_3_REVERSED = false;
  /**
   * The SDK's 600-2400 us may stop the Super Servo Plus short of its top speed (melonbotics publishes no range): balls
   * wedged on the early rollers at "full" power (19 Nov Volley Tuning). 600/2400 puts back the SDK's default.
   */
  public static double PWM_LOWER_US = 500;
  public static double PWM_UPPER_US = 2500;

  // ---- Hardware --------------------------------------------------------
  private final CrServo indexerServoL;
  private final CrServo indexerServoR;
  /** Null until the robot configuration has it. */
  private final CrServo indexerServo3;

  public enum IndexerState {
    STOP, LOAD, STAGE, FEED, FEED_ALONE, EJECT
  }

  public IndexerSubsystem(HardwareMap hardwareMap) {
    super(FEED_POWER); // A volley's (Lebot Teleop RB) feed power can be lower
    // Independent stages, retaining their verified forward directions.
    indexerServoL = new CrServo(hardwareMap, HardwareNames.INDEXER_SERVO_LEFT, true);
    indexerServoR = new CrServo(hardwareMap, HardwareNames.INDEXER_SERVO_RIGHT, false);
    indexerServo3 = OptionalHardware.find(hardwareMap, CRServo.class, HardwareNames.INDEXER_SERVO_3) == null
        ? null : new CrServo(hardwareMap, HardwareNames.INDEXER_SERVO_3, SERVO_3_REVERSED);
    for (CrServo s : new CrServo[] {indexerServoL, indexerServoR, indexerServo3}) {
      if (s != null) { s.setPwmRange(PWM_LOWER_US, PWM_UPPER_US); }
    }

    setIndexerState(IndexerState.STOP);
  }

  /** Logical {upstream, last roller} powers, separating loading from shot staging and feeding. */
  static double[] powersFor(IndexerState state, double power) {
    double feed = Math.max(0, Math.min(1, power));
    switch (state) {
      case LOAD:
        return new double[] {feed, Math.min(feed, LAST_ROLLER_LOAD_POWER)};
      case STAGE:
        return new double[] {feed, 0.0};
      case STOP:
        return new double[] {0.0, 0.0};
      case FEED:
        return new double[] {feed, feed};
      case FEED_ALONE: // The last roller feeds its ball; the balls behind stay where they are
        return new double[] {0.0, feed};
      case EJECT:
        return new double[] {-EJECT_POWER, -EJECT_POWER};
      default:
        throw new IllegalArgumentException("Unknown indexer state " + state);
    }
  }

  public void setIndexerState(IndexerState newIndexerState) {
    setIndexerState(newIndexerState, feedPower());
  }

  /** Apply state and power together: no brief forward pulse on release when power changes. */
  public void setIndexerState(IndexerState newIndexerState, double power) {
    setState(newIndexerState, power);
  }

  @Override
  void write(IndexerState state, double feedPower) {
    double[] powers = powersFor(state, feedPower);
    indexerServoL.setPower(powers[0]);
    indexerServoR.setPower(powers[1]);
    if (indexerServo3 != null) {
      indexerServo3.setPower(powers[0]);
    }
  }

  public IndexerState getIndexerState() {
    return state();
  }

  @Override
  public void periodic() {
    Logger.recordOutput("Indexer/State", state());
    Logger.recordOutput("Indexer/CommandedPower", indexerServoL.getCommandedPower());
    Logger.recordOutput("Indexer/UpstreamPower", indexerServoL.getCommandedPower());
    Logger.recordOutput("Indexer/LastRollerPower", indexerServoR.getCommandedPower());
    Logger.recordOutput("Indexer/Servo3Power", indexerServo3 == null ? Double.NaN : indexerServo3.getCommandedPower());
  }
}
