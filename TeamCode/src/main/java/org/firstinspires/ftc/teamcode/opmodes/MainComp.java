package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/**
 * Lebot Teleop with the flywheels held on their target. With the shooter's hold add of 20 rpm + 20 rpm per volt
 * under 13.4 V the wheels ran a median 36-48 rpm over the target at 11.5-12.3 V (5 Dec, Sydney), so the mean-within-50
 * shot gate passed only about 40% of the time; the wheels hold 6-13 rpm under what is sent at both voltages, so a flat
 * 10 rpm centres them. The gate itself is unchanged.
 *
 * <p>The cameras run {@link CompCameras}' setting.
 *
 * <p>These settings are static and outlive the OpMode, so they go back to Lebot Teleop's at STOP.
 */
@TeleOp(name = "Lebob Teleop Comp", group = "Robot")
public class MainComp extends Main {
  public static final double COMP_HOLD_UNDER_RPM = 10;
  public static final double COMP_HOLD_UNDER_RPM_PER_VOLT = 0;

  // Read when the class loads, before this OpMode has changed them
  private static final double NORMAL_HOLD_UNDER_RPM = ShooterSubsystem.HOLD_UNDER_RPM;
  private static final double NORMAL_HOLD_UNDER_RPM_PER_VOLT = ShooterSubsystem.HOLD_UNDER_RPM_PER_VOLT;

  @Override
  protected void onPsiKitInit() {
    ShooterSubsystem.HOLD_UNDER_RPM = COMP_HOLD_UNDER_RPM;
    ShooterSubsystem.HOLD_UNDER_RPM_PER_VOLT = COMP_HOLD_UNDER_RPM_PER_VOLT;
    CompCameras.apply();
    super.onPsiKitInit();
  }

  /** Starts from the auto's end pose, as Lebot Teleop does. */
  @Override
  protected boolean usesAutoPose() {
    return true;
  }

  @Override
  protected void onPsiKitStop() {
    try {
      super.onPsiKitStop();
    } finally {
      ShooterSubsystem.HOLD_UNDER_RPM = NORMAL_HOLD_UNDER_RPM;
      ShooterSubsystem.HOLD_UNDER_RPM_PER_VOLT = NORMAL_HOLD_UNDER_RPM_PER_VOLT;
      CompCameras.restore();
    }
  }
}
