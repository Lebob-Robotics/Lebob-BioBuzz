package org.firstinspires.ftc.teamcode.shooting.volley;

import static org.junit.Assert.*;
import java.util.ArrayList;
import java.util.List;
import org.junit.Test;

public class VolleyAutoTunerTest {
  private static void trial(VolleyAutoTuner tuner, String mark, double seconds) {
    trial(tuner, seconds, mark, mark, mark, mark);
  }

  private static void trial(VolleyAutoTuner tuner, double seconds, String... marks) {
    VolleyAutoTuner.Settings s = tuner.current();
    VolleyCalibration c = tuner.calibration();
    c.startVolley(s.firstTrim, s.laterTrim);
    for (String mark : marks) { c.fed().headingTrimDeg = s.headingTrim; c.mark(mark); }
    tuner.completed(c.balls(), seconds, "four detected balls");
  }

  /** The setting searched after {@code p}: settings that repeat an earlier one are skipped. */
  private static int next(int p) {
    do { p++; } while (p < VolleyAutoTuner.profileCount() && VolleyAutoTuner.DUPLICATE[p]);
    return p;
  }
  /** The second setting searched: 2, since setting 1 repeats setting 0 now the indexer is 1 in every setting. */
  private static final int SECOND = next(0);

  /** Runs every setting with one good volley and fills the rest of its trials with bounces. */
  private static VolleyAutoTuner throughAllSettings(String... goodMarks) {
    VolleyAutoTuner t = new VolleyAutoTuner();
    for (int p = 0; p < VolleyAutoTuner.profileCount(); p = next(p)) {
      assertEquals(p, t.current().profile);
      trial(t, 2 + p, goodMarks);
      for (int i = 1; i < VolleyAutoTuner.MAX_TRIALS_PER_PROFILE; i++) { trial(t, "BOUNCE", 2); }
    }
    return t;
  }

  @Test public void settingsAdvanceAutomaticallyAndNeverCertifyBounces() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    for (int p = 0; p < VolleyAutoTuner.profileCount(); p = next(p)) {
      assertEquals(p, t.current().profile);
      // All bounces: a poor setting is dropped after POOR_TRIALS volleys.
      for (int i = 0; i < VolleyAutoTuner.POOR_TRIALS; i++) { trial(t, "BOUNCE", 2); }
    }
    assertFalse(t.done());
    assertEquals(0, t.current().profile);
  }

  @Test public void firstBounceExploresHoodWithoutAnyManualAdjustment() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    assertEquals(0, t.current().firstTrim, 0);
    trial(t, "BOUNCE", 2);
    assertNotEquals(0, t.current().firstTrim, 0);
    assertNotEquals(0, t.current().laterTrim, 0);
  }

  @Test public void directionalMissStillMovesTheSearchInTheCorrectDirection() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, "SHORT", 2);
    assertTrue(t.current().firstTrim < 0);
    assertTrue(t.current().laterTrim < 0);
  }

  @Test public void twoGoodVolleysInARowConfirmTheSetting() {
    // Volley Tuning took 20+ volleys a spot searching every setting; two good in a row now ends it
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, 2, "IN", "IN", "BOUNCE", "IN");
    assertFalse("one good volley isn't enough", t.done());
    assertEquals(0, t.current().profile);
    trial(t, 2, "IN", "IN", "LONG", "IN");
    assertTrue(t.done());
    assertEquals(0, t.current().profile);
  }

  @Test public void aConfirmedSettingIsSolidOnlyAfterFourGoodInARow() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, 2, "IN", "IN", "BOUNCE", "IN");
    trial(t, 2, "IN", "IN", "IN", "IN");
    assertTrue(t.done());
    assertFalse("two good volleys confirm, not solid", t.solid());
    trial(t, "IN", 2);
    assertFalse(t.solid());
    trial(t, 2, "IN", "IN", "SHORT", "IN");
    assertTrue(t.solid());
    trial(t, 2, "IN", "BOUNCE", "BOUNCE", "IN"); // A miss reopens it
    assertFalse(t.done());
    assertFalse(t.solid());
  }

  @Test public void progressSaysDoneOnlyWhenTheSpotIsFinished() {
    // Volley Tuning shows this first; 29 Nov "it's not clear when a spot is done"
    VolleyAutoTuner t = new VolleyAutoTuner();
    assertTrue(t.progress(true), t.progress(true).startsWith("SEARCHING: setting 1/"));
    trial(t, 2, "IN", "IN", "BOUNCE", "IN");
    trial(t, 2, "IN", "IN", "IN", "IN");
    assertEquals("a backward spot is finished once confirmed", "DONE", t.progress(false));
    assertTrue(t.finished(false));
    assertFalse("a hooded spot needs four good in a row", t.finished(true));
    assertTrue(t.progress(true), t.progress(true).startsWith("NEARLY DONE: "));
    trial(t, "IN", 2);
    trial(t, "IN", 2);
    assertEquals("DONE", t.progress(true));
    assertTrue(t.finished(true));
  }

  @Test public void unseenVolleysDontBreakOrExtendTheStreak() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    for (int i = 0; i < 3; i++) { trial(t, "IN", 2); }
    trial(t, 2, "IN", "IN", "IN", VolleyCalibration.UNSEEN);
    assertEquals(3, t.streak());
    trial(t, "IN", 2);
    assertTrue(t.solid());
  }

  @Test public void aConfirmedSettingShootsAtTheMiddleOfTheTrimsThatScored() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, "SHORT", 2); // Moves the trims off 0 so the two good volleys fire at different ones
    double firstGood = t.current().firstTrim;
    trial(t, "IN", 2);
    double secondGood = t.current().firstTrim;
    trial(t, "IN", 2);
    assertFalse("the SHORT volley holds the last ones' share at 67%", t.done());
    double thirdGood = t.current().firstTrim;
    trial(t, "IN", 2);
    assertTrue(t.done());
    double lo = Math.min(firstGood, Math.min(secondGood, thirdGood));
    double hi = Math.max(firstGood, Math.max(secondGood, thirdGood));
    assertTrue(t.best().firstTrim >= lo - 1e-9 && t.best().firstTrim <= hi + 1e-9);
    assertEquals(t.calibration().firstSearch().centre(), t.best().firstTrim, 1e-9);
  }

  @Test public void twoGoodVolleysAfterHalfInOnesDontConfirm() {
    // 19 Nov spot 7: 2, 2 then 3, 3 IN confirmed it with half the balls in
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, 2, "IN", "LONG", "IN", "LONG");
    trial(t, 2, "IN", "BOUNCE", "IN", "BOUNCE");
    trial(t, 2, "IN", "LONG", "IN", "IN");
    trial(t, 2, "IN", "LONG", "IN", "IN");
    assertFalse(t.done());
    assertTrue(t.status(), t.status().contains("needs 75%"));
    trial(t, "IN", 2);
    trial(t, "IN", 2); // 3, 3, 4, 4 of the last four: 88%
    assertTrue(t.done());
  }

  @Test public void aMissBetweenGoodVolleysStartsTheCountOver() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, "IN", 2);
    trial(t, 2, "IN", "BOUNCE", "SHORT", "BOUNCE");
    trial(t, "IN", 2);
    assertFalse(t.done());
    trial(t, "IN", 2);
    assertTrue(t.done());
  }

  @Test public void threeOfFourInCountsAsAGoodVolley() {
    VolleyAutoTuner t = throughAllSettings("IN", "IN", "BOUNCE", "IN");
    assertTrue(t.status().startsWith("CONFIRM"));
  }

  @Test public void twoOfFourInIsNotGood() {
    VolleyAutoTuner t = throughAllSettings("IN", "IN", "BOUNCE", "SHORT");
    assertFalse(t.status().startsWith("CONFIRM"));
    assertEquals(0, t.current().profile);
  }

  @Test public void bestPrefersMoreInsOverSpeed() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, 2, "IN", "IN", "BOUNCE", "IN"); // Setting 1: three IN, fast
    for (int i = 1; i < VolleyAutoTuner.MAX_TRIALS_PER_PROFILE; i++) { trial(t, "BOUNCE", 2); }
    trial(t, 9, "IN", "IN", "IN", "IN"); // Setting 2: four IN, slow
    for (int i = 1; i < VolleyAutoTuner.MAX_TRIALS_PER_PROFILE; i++) { trial(t, "BOUNCE", 2); }
    for (int p = next(SECOND); p < VolleyAutoTuner.profileCount(); p = next(p)) {
      for (int i = 0; i < VolleyAutoTuner.POOR_TRIALS; i++) { trial(t, "BOUNCE", 2); }
    }
    assertTrue(t.status().startsWith("CONFIRM"));
    assertEquals(SECOND, t.current().profile);
  }

  @Test public void twoConfirmationMissesReopenTheSearch() {
    VolleyAutoTuner t = throughAllSettings("IN", "IN", "IN", "IN");
    trial(t, "BOUNCE", 2);
    assertTrue(t.status().startsWith("CONFIRM"));
    trial(t, "BOUNCE", 2);
    assertFalse(t.status().startsWith("CONFIRM"));
    assertFalse(t.done());
  }

  @Test public void nextSettingStartsFromTheTrimLearnedAtTheLastOne() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    // Push setting 1's searches short until they score low, then let it run out of trials.
    trial(t, "SHORT", 2);
    assertTrue(t.current().firstTrim < 0 && t.current().laterTrim < 0);
    trial(t, "IN", 2);
    double first = t.calibration().firstSearch().centre(), later = t.calibration().laterSearch().centre();
    assertTrue(first < 0 && later < 0);
    // Collision marks use up the trials without moving the searches.
    for (int i = 2; i < VolleyAutoTuner.MAX_TRIALS_PER_PROFILE; i++) { trial(t, VolleyCalibration.HIT, 2); }
    assertEquals(SECOND, t.current().profile);
    assertEquals(first, t.current().firstTrim, 1e-9);
    assertEquals(later, t.current().laterTrim, 1e-9);
    trial(t, "BOUNCE", 2); // A bounce with no IN yet explores around the learned start, not around 0
    assertEquals(first + 1, t.current().firstTrim, 1e-9);
  }

  @Test public void poorSettingIsDroppedAfterThreeVolleys() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, 2, "IN", "BOUNCE", "BOUNCE", "SHORT");
    trial(t, "BOUNCE", 2);
    assertEquals(0, t.current().profile);
    trial(t, 2, "BOUNCE", "LONG", "IN", "BOUNCE");
    assertEquals(SECOND, t.current().profile);
  }

  @Test public void shortAndLongMissesDoNotDropASetting() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, 2, "LONG", "SHORT", "BOUNCE", "SHORT");
    trial(t, 2, "SHORT", "LONG", "LONG", "LONG");
    trial(t, 2, "IN", "SHORT", "LONG", "LONG");
    assertEquals(0, t.current().profile);
  }

  @Test public void newSettingStartsFromTheMostSimilarFeed() {
    boolean[] tried = new boolean[VolleyAutoTuner.profileCount()];
    for (int i : new int[] {0, 2, 4, 5}) { tried[i] = true; } // The searched settings before 7
    // Setting 7 (feed 0.8, boost 100) learns from setting 3 (feed 0.8), not from setting 6 (0.3).
    assertEquals(2, VolleyAutoTuner.similarSetting(6, tried));
    tried[2] = false;
    int next = VolleyAutoTuner.similarSetting(6, tried); // Then feed 1.0 or 0.6, both 0.2 away
    assertTrue(next == 0 || next == 4);
    assertEquals(-1, VolleyAutoTuner.similarSetting(0, new boolean[VolleyAutoTuner.profileCount()]));
  }

  @Test public void settingWithTwoInVolleyIsNotDroppedEarly() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, 2, "IN", "IN", "BOUNCE", "SHORT");
    for (int i = 1; i < VolleyAutoTuner.MAX_TRIALS_PER_PROFILE - 1; i++) { trial(t, "BOUNCE", 2); }
    assertEquals(0, t.current().profile);
    trial(t, "BOUNCE", 2);
    assertEquals(SECOND, t.current().profile);
  }

  @Test public void estimatePicksTheSettingWithTheBestInRateNotOneLuckyVolley() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    assertNull(t.estimate());
    trial(t, 1, "IN", "IN", "IN", "IN"); // Setting 1: one perfect volley, fastest
    for (int i = 0; i < 2; i++) { trial(t, 2, "BOUNCE", "BOUNCE", "BOUNCE", "IN"); } // ...then it bounces
    trial(t, 2, "BOUNCE", "SHORT", "LONG", "SHORT");
    trial(t, 2, "BOUNCE", "BOUNCE", "BOUNCE", "BOUNCE");
    trial(t, 2, "BOUNCE", "BOUNCE", "BOUNCE", "BOUNCE");
    assertEquals(SECOND, t.current().profile);
    // Setting 2: slower, but 3 of 4 each time (two good in a row then end it)
    trial(t, 5, "IN", "IN", "BOUNCE", "IN");
    assertEquals(0, t.best().profile); // The search's best is still the fastest four-IN volley
    assertEquals(SECOND, t.estimate().profile); // The estimate goes on the IN rate
    assertEquals((3 + 1.0) / (4 + 2.0), t.estimateRate(), 1e-9);
    trial(t, 5, "IN", "IN", "BOUNCE", "IN"); // Good twice in a row: confirmed
    assertTrue(t.done());
    assertEquals(SECOND, t.best().profile);
    assertEquals(SECOND, t.estimate().profile);
  }

  @Test public void seededProgressReplaysIdentically() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    List<String> lines = new ArrayList<>();
    lines.add(VolleyCalibration.CSV_HEADER + ",profile,trialSeconds,releaseReason");
    String[][] volleys = {{"SHORT", "SHORT", "SHORT", "SHORT"}, {"IN", "IN", "LONG", "IN"}};
    for (int v = 0; v < VolleyAutoTuner.MAX_TRIALS_PER_PROFILE + 3; v++) {
      String[] marks = v < volleys.length ? volleys[v] : new String[] {"BOUNCE", "LONG", "IN", "SHORT"};
      VolleyAutoTuner.Settings settings = t.current();
      VolleyCalibration c = t.calibration();
      c.startVolley(settings.firstTrim, settings.laterTrim);
      for (String m : marks) {
        c.fed();
        VolleyCalibration.Ball b = c.mark(m);
        lines.add(c.row("s", b, settings.boostRpm, settings.fastRecovery, 600, 12)
            + "," + settings.profile + ",2.0,four detected balls");
      }
      t.completed(c.balls(), 2, "four detected balls");
    }
    VolleyAutoTuner restored = new VolleyAutoTuner(); restored.replay(lines);
    assertEquals(SECOND, t.current().profile); // One bounce per volley is not poor: setting 2 keeps searching
    assertEquals(t.status(), restored.status());
    assertEquals(t.current().firstTrim, restored.current().firstTrim, 0);
    assertEquals(t.current().laterTrim, restored.current().laterTrim, 0);
  }

  @Test public void unseenOrAbortedTrialsDoNotAdvanceOrConfirm() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    for (int i = 0; i < 20; i++) { trial(t, VolleyCalibration.UNSEEN, 12); }
    assertEquals(0, t.current().profile);
    assertFalse(t.done());
  }

  @Test public void profileFeedPowerIsFrozenEvenAfterCollisionMarks() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, VolleyCalibration.HIT, 2);
    assertEquals(t.current().feeder, t.calibration().feedPower(), 0);
  }

  @Test public void replayRestoresTheSameAutomaticProgressAndConfirmedResult() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    List<String> lines = new ArrayList<>();
    String header = VolleyCalibration.CSV_HEADER + ",profile,trialSeconds,releaseReason";
    lines.add(header);
    for (int volley = 0; volley < VolleyAutoTuner.profileCount() * VolleyAutoTuner.MAX_TRIALS_PER_PROFILE + 3; volley++) {
      VolleyAutoTuner.Settings settings = t.current();
      VolleyCalibration c = t.calibration();
      c.startVolley(settings.firstTrim, settings.laterTrim);
      for (int i = 0; i < 4; i++) {
        c.fed();
        VolleyCalibration.Ball b = c.mark("IN");
        lines.add(c.row("session", b, settings.boostRpm, settings.fastRecovery, 600, 12)
            + "," + settings.profile + ",2.0,four detected balls");
      }
      t.completed(c.balls(), 2, "four detected balls");
    }
    VolleyAutoTuner restored = new VolleyAutoTuner(); restored.replay(lines);
    assertTrue(t.done()); assertTrue(restored.done());
    assertEquals(t.current().profile, restored.current().profile);
    assertEquals(t.current().firstTrim, restored.current().firstTrim, 0);
    assertEquals(t.current().laterTrim, restored.current().laterTrim, 0);
  }
  @Test public void repeatedDeliveryTimeoutsTryAnotherSettingWithoutOperatorAdjustment() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    for (int n = 0; n < 2; n++) {
      VolleyCalibration c = t.calibration();
      c.startVolley(); c.finishVolley();
      for (int i = 0; i < 4; i++) { c.mark(VolleyCalibration.UNSEEN); }
      t.completed(c.balls(), 12, "timeout");
    }
    assertEquals(SECOND, t.current().profile);
    assertFalse(t.done());
  }

  @Test public void laterObservedFailureReopensEvenAConfirmedSetting() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    for (int i = 0; i < 2 * VolleyAutoTuner.profileCount() + 3; i++) { trial(t, "IN", 2); }
    assertTrue(t.done());
    trial(t, "BOUNCE", 2);
    assertFalse(t.done());
  }

  @Test public void leftRightMarksAutomaticallyCorrectAim() {
    VolleyAutoTuner t = new VolleyAutoTuner();
    trial(t, "LEFT", 2);
    assertTrue(t.current().headingTrim < 0);
    assertEquals(0, t.current().firstTrim, 0);
    assertEquals(0, t.current().laterTrim, 0);
    double before = t.current().headingTrim;
    trial(t, "RIGHT", 2);
    assertTrue(t.current().headingTrim > before);
    for (int i = 0; i < 30; i++) { trial(t, "LEFT", 2); }
    assertTrue(Math.abs(t.current().headingTrim) <= 8);
  }

}
