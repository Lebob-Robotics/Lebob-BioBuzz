package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static org.junit.Assert.*;
import java.util.Arrays;
import java.util.List;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.junit.Test;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyAutoTuner;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleyCalibration;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleySettings;
import org.firstinspires.ftc.teamcode.shooting.volley.VolleySpotDrive;

public class VolleyTuningDataTest {
  @Test public void positionsResumeSeparatelyAndGlobalResetIsPreserved() {
    List<String> lines = Arrays.asList("session,mark,spot", "a,IN,0", "a,LONG,1", "b,RESET,-1", "b,IN,1");
    assertEquals(Arrays.asList(lines.get(0), lines.get(1), lines.get(3)), VolleyTuning.rowsForSpot(lines, 0));
    assertEquals(1, VolleyTuning.lastSpot(lines));
    assertEquals(0, VolleyTuning.lastSpot(lines.subList(0, 4)));
  }

  @Test public void startsAtTheSetSpotOrResumesTheLastOne() {
    List<String> lines = Arrays.asList("session,mark,spot", "a,IN,0", "a,LONG,1");
    assertEquals(4, VolleyTuning.startSpot(4, lines));
    assertEquals(1, VolleyTuning.startSpot(-1, lines));
    assertEquals(1, VolleyTuning.startSpot(99, lines)); // Off the grid: resume
  }

  @Test public void resetRowsMatchTheNewSchema() {
    String[] names = VolleyTuning.CSV_HEADER.split(",", -1);
    String[] cells = VolleyTuning.resetCsvRow("new").split(",", -1);
    assertEquals(names.length, cells.length);
    for (int i = 0; i < names.length; i++) {
      if (names[i].equals("mark")) { assertEquals("RESET", cells[i]); }
      if (names[i].equals("spot")) { assertEquals("-1", cells[i]); }
    }
  }

  @Test public void onlyNearbyConfirmedSpotsCanSupplyTeleOpSettings() {
    boolean[] known = new boolean[10]; known[0] = true;
    assertEquals(0, VolleySettings.nearestSpot(new FieldPose(-1, -0.32, 0), -0.44, -0.32, known));
    assertEquals(0, VolleySettings.nearestSpot(new FieldPose(1, 0.32, 0), 0.44, 0.32, known));
    assertEquals(-1, VolleySettings.nearestSpot(new FieldPose(1, 1, 0), -0.44, -0.32, known));
    known[0] = false;
    assertEquals(-1, VolleySettings.nearestSpot(new FieldPose(-1, -0.32, 0), -0.44, -0.32, known));
  }
  @Test public void actualWrittenRowsResumeTheSameAutomaticCandidate() {
    VolleyAutoTuner tuner =
        new VolleyAutoTuner();
    java.util.ArrayList<String> lines = new java.util.ArrayList<>();
    lines.add(VolleyTuning.CSV_HEADER);
    for (int v = 0; v < 8; v++) {
      VolleyAutoTuner.Settings settings = tuner.current();
      VolleyCalibration c = tuner.calibration();
      c.startVolley(settings.firstTrim, settings.laterTrim);
      for (int i = 0; i < 4; i++) {
        c.fed();
        VolleyCalibration.Ball b = c.mark("BOUNCE");
        String row = VolleyTuning.resultRow("s", c, b, settings, 0, new double[]{-1, -.32}, 2, "four detected balls");
        assertEquals(VolleyTuning.CSV_HEADER.split(",", -1).length, row.split(",", -1).length);
        lines.add(row);
      }
      tuner.completed(c.balls(), 2, "four detected balls");
    }
    VolleyAutoTuner restored =
        new VolleyAutoTuner();
    restored.replay(VolleyTuning.rowsForSpot(lines, 0));
    assertEquals(4, tuner.current().profile); // 8 bounce volleys: settings 0 and 2 dropped after 3 each (1 and 3 repeat them)
    assertEquals(tuner.current().profile, restored.current().profile);
    assertEquals(tuner.current().firstTrim, restored.current().firstTrim, 0);
  }

  @Test public void rowsBySpotMatchesRowsForSpotOnTheRegionalsCsv() throws java.io.IOException {
    List<String> lines = new java.util.ArrayList<>();
    try (java.io.BufferedReader in = new java.io.BufferedReader(new java.io.InputStreamReader(
        getClass().getResourceAsStream("/volley/VolleyTuning_20261115.csv"), "UTF-8"))) {
      for (String line = in.readLine(); line != null; line = in.readLine()) { lines.add(line); }
    }
    assertSameAsRowsForSpot(lines);
  }

  @Test public void rowsBySpotMatchesRowsForSpotOnOddRows() {
    assertSameAsRowsForSpot(Arrays.asList());
    assertSameAsRowsForSpot(Arrays.asList("session,mark", "a,IN"));
    assertSameAsRowsForSpot(Arrays.asList("session,mark,spot", "a,IN,0", "a,LONG,1", "b,RESET,-1", "b,IN,1",
        "c", "c,RESET", "c,IN,05", "c,IN, 2", "c,IN,16", "c,IN,17", "d,RESET,3", "d,IN,2,extra"));
  }

  private static void assertSameAsRowsForSpot(List<String> lines) {
    List<List<String>> bySpot = VolleyTuning.rowsBySpot(lines, VolleySpotDrive.SPOTS);
    assertEquals(VolleySpotDrive.SPOTS, bySpot.size());
    for (int i = 0; i < VolleySpotDrive.SPOTS; i++) {
      assertEquals("spot " + i, VolleyTuning.rowsForSpot(lines, i), bySpot.get(i));
    }
  }


  @Test public void rbGoesOnOnceEveryBallThatLeftIsMarked() {
    // 30 Nov, spot 8 at 331 s: three balls detected, three marked, the fourth still in the robot. RB then did nothing
    assertTrue(VolleyTuning.restNeverLeft(3, 3));
    // Spot 7 at 798 s: two balls out and neither marked yet: RB still waits for those
    assertFalse(VolleyTuning.restNeverLeft(0, 2));
    assertTrue("a volley where nothing left", VolleyTuning.restNeverLeft(0, 0));
  }

  @Test public void aSpotWithOnlyOldFlywheelRowsStartsOverAndTheOthersCarryOn() {
    List<String> lines = Arrays.asList("session,mark,spot", "old,IN,3", "old,IN,7", "new,IN,7", "new,IN,17");
    assertEquals(true, VolleyTuning.onlyOlder(lines, 3, "new"));
    assertEquals("shot on the new flywheels", false, VolleyTuning.onlyOlder(lines, 7, "new"));
    assertEquals(false, VolleyTuning.onlyOlder(lines, 17, "new"));
    assertEquals("never shot: nothing to start over", false, VolleyTuning.onlyOlder(lines, 5, "new"));
    assertEquals("no such session: all carried on", false, VolleyTuning.onlyOlder(lines, 3, "missing"));
    assertEquals(false, VolleyTuning.onlyOlder(lines, 3, ""));
  }

  @Test public void aResetForOneSpotLeavesTheOthersAlone() {
    String header = VolleyTuning.CSV_HEADER;
    String reset3 = VolleyTuning.resetCsvRow("new", 3);
    List<String> lines = Arrays.asList("session,mark,spot", "old,IN,3", "old,IN,7", "new,RESET,3", "new,IN,3");
    assertEquals(Arrays.asList(lines.get(0), lines.get(1), lines.get(3), lines.get(4)), VolleyTuning.rowsForSpot(lines, 3));
    assertEquals(Arrays.asList(lines.get(0), lines.get(2)), VolleyTuning.rowsForSpot(lines, 7));
    List<List<String>> bySpot = VolleyTuning.rowsBySpot(lines, 8);
    assertEquals(VolleyTuning.rowsForSpot(lines, 3), bySpot.get(3));
    assertEquals(VolleyTuning.rowsForSpot(lines, 7), bySpot.get(7));
    String[] names = header.split(",", -1);
    String[] cells = reset3.split(",", -1);
    assertEquals(names.length, cells.length);
    for (int i = 0; i < names.length; i++) {
      if (names[i].equals("spot")) { assertEquals("3", cells[i]); }
      if (names[i].equals("mark")) { assertEquals(VolleyCalibration.RESET, cells[i]); }
    }
  }
}
