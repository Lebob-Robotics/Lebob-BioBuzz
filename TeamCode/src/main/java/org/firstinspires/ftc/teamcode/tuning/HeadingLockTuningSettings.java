package org.firstinspires.ftc.teamcode.tuning;

import com.bylazar.configurables.annotations.Configurable;

/** Heading Lock Tuning's buttons from Panels, for a run without the gamepad. Each is cleared as it is read. */
@Configurable
public final class HeadingLockTuningSettings {
  private HeadingLockTuningSettings() {}

  public static boolean PRESS_A = false; // Run the test
  public static boolean PRESS_B = false; // Stop it
}
