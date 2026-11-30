package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.tuning.ShotTuningSettings;
import org.firstinspires.ftc.teamcode.tuning.TuningResume;
import org.junit.Test;

/** A carried-on session goes back to the backward spots in REDO_BACK_SPOTS: G4, left in CONFIRM on 30 Nov. */
public class ShotTuningRedoTest {
  @Test public void onlyTheListedBackwardSpotIsStillToDo() {
    String was = ShotTuningSettings.REDO_BACK_SPOTS;
    try {
      ShotTuningSettings.REDO_BACK_SPOTS = "4";
      assertTrue(ShotTuning.redo(TuningResume.key(true, 4)));
      assertFalse(ShotTuning.redo(TuningResume.key(true, 3)));
      assertFalse(ShotTuning.redo(TuningResume.key(true, 5)));
      assertFalse("the front spot of the same number", ShotTuning.redo(TuningResume.key(false, 4)));
      ShotTuningSettings.REDO_BACK_SPOTS = "";
      assertFalse(ShotTuning.redo(TuningResume.key(true, 4)));
    } finally {
      ShotTuningSettings.REDO_BACK_SPOTS = was;
    }
  }
}
