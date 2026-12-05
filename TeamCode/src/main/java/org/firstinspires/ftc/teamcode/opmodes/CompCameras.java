package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/**
 * The venue's camera setting for the Comp OpModes: 2 ms / gain 20. Standing still at 0.7-1.8 m (5 Dec, 09:48-09:56
 * Perth) the tag margins were 128-148 left and 125-143 right, while at 4 ms / gain 60 the right frame was 59% clipped
 * white and found no tag. The setting is static and outlives the OpMode, so {@link #restore} puts the normal one back
 * at STOP.
 */
public final class CompCameras {
  public static final int EXPOSURE_MS = 2;
  public static final int GAIN = 20;

  // Read when the class loads, before a Comp OpMode has changed them
  private static final int NORMAL_EXPOSURE_MS = VisionSubsystem.COMP_EXPOSURE_MS;
  private static final int NORMAL_GAIN = VisionSubsystem.COMP_GAIN;

  private CompCameras() {}

  public static void apply() {
    VisionSubsystem.COMP_EXPOSURE_MS = EXPOSURE_MS;
    VisionSubsystem.COMP_GAIN = GAIN;
  }

  public static void restore() {
    VisionSubsystem.COMP_EXPOSURE_MS = NORMAL_EXPOSURE_MS;
    VisionSubsystem.COMP_GAIN = NORMAL_GAIN;
  }
}
