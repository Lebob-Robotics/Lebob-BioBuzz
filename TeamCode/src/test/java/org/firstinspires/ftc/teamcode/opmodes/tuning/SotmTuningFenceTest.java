package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.tuning.SotmTuningSettings;
import org.junit.Test;

/** SOTM Tuning stays on the half it is kept to: on 1 Dec it drove itself to the far half twice. */
public class SotmTuningFenceTest {
  @Test public void theRobotIsStoppedBeforeItLeavesItsHalf() {
    double was = SotmTuningSettings.KEEP_X_ABOVE_M;
    try {
      SotmTuningSettings.KEEP_X_ABOVE_M = 0.25;
      double[] still = {0, 0, 0};
      assertTrue(SotmTuning.insideFence(new FieldPose(1.3, 0.5, 0), still));
      assertFalse(SotmTuning.insideFence(new FieldPose(0.1, 0.5, 0), still));
      assertFalse(SotmTuning.insideFence(new FieldPose(-1.0, -1.2, 0), still));
      // Still inside but driving at the far half fast enough to end up there
      assertFalse(SotmTuning.insideFence(new FieldPose(0.4, 0.5, 0), new double[] {-1.2, 0, 0}));
      assertTrue(SotmTuning.insideFence(new FieldPose(0.4, 0.5, 0), new double[] {1.2, 0, 0}));
      assertTrue(SotmTuning.insideFence(new FieldPose(1.0, 0.5, 0), new double[] {0, -1.2, 0}));
      SotmTuningSettings.KEEP_X_ABOVE_M = -9; // The whole field
      assertTrue(SotmTuning.insideFence(new FieldPose(-1.0, -1.2, 0), still));
    } finally {
      SotmTuningSettings.KEEP_X_ABOVE_M = was;
    }
  }
}
