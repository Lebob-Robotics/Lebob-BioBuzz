package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.psilynx.psikit.core.Logger;
import org.firstinspires.ftc.teamcode.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.OptionalHardware;

/**
 * The Pollen ramp: one goBILDA torque servo (fitted 3 Dec in place of the REV one), RampServo on Expansion Hub servo
 * port 1, stowed or deployed. It is stowed when an OpMode INITs, so the servo holds it there instead of letting it
 * flop, and TeleOp's D-pad up toggles it. Find the two positions with the Ramp Servo Check OpMode.
 */
public class RampSubsystem extends SubsystemBase {
  /** False sends nothing to the servo, so the ramp is limp: for a servo whose two pulses below aren't found yet. */
  public static boolean POSITIONS_SET = true;
  /**
   * The pulse the Hub sends for each, found with Ramp Servo Check on 3 Dec for the goBILDA servo. The REV servo's
   * were 1380 and 490 us, other angles on this one. Deployed was 1270 until 4 Dec, 1310 until 5 Dec.
   */
  public static double STOWED_US = 2340;
  public static double DEPLOYED_US = 1320;
  /** The pulse that setPosition's 0 and 1 send: the goBILDA servo's whole travel. The SDK's default is 600-2400. */
  public static final double PWM_LOWER_US = 500;
  public static final double PWM_UPPER_US = 2500;

  private final Servo servo; // Null until the robot configuration has RampServo
  private boolean commanded = false;
  private boolean deployed = false;
  private double written = Double.NaN;

  public RampSubsystem(HardwareMap hardwareMap) {
    servo = OptionalHardware.find(hardwareMap, Servo.class, HardwareNames.RAMP_SERVO);
    widenRange(servo);
  }

  /** Sets the pulse range the positions are in, before anything is sent to servo. */
  public static void widenRange(Servo servo) {
    if (servo instanceof PwmControl) {
      ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(PWM_LOWER_US, PWM_UPPER_US));
    }
  }

  public void setDeployed(boolean deployed) {
    this.deployed = deployed;
    commanded = true;
  }

  public void toggle() {
    setDeployed(!deployed);
  }

  public boolean isDeployed() {
    return deployed;
  }

  /** False when the robot configuration has no RampServo: the ramp then does nothing. */
  public boolean isPresent() {
    return servo != null;
  }

  static double positionFor(boolean deployed) {
    return toPosition(deployed ? DEPLOYED_US : STOWED_US);
  }

  /** The setPosition value that sends this pulse, in {@link #PWM_LOWER_US}-{@link #PWM_UPPER_US}. */
  static double toPosition(double us) {
    return Math.max(0, Math.min(1, (us - PWM_LOWER_US) / (PWM_UPPER_US - PWM_LOWER_US)));
  }

  @Override
  public void periodic() {
    double position = positionFor(deployed);
    // Only on a change: every servo write is a trip over the hub link the loop waits on
    if (servo != null && POSITIONS_SET && commanded && position != written) {
      servo.setPosition(position);
      written = position;
    }
    Logger.recordOutput("Ramp/Present", servo != null);
    Logger.recordOutput("Ramp/PositionsSet", POSITIONS_SET);
    Logger.recordOutput("Ramp/Deployed", deployed);
    Logger.recordOutput("Ramp/Position", Double.isNaN(written) ? -1 : written);
  }
}
