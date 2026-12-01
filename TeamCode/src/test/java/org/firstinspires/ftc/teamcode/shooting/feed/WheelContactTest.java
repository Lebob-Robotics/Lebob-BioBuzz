package org.firstinspires.ftc.teamcode.shooting.feed;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class WheelContactTest {
  @Test
  public void aSharpFallAtSteadyTargetIsATouch() {
    WheelContact c = new WheelContact();
    assertFalse(c.update(-1.0, false, 3400, 3400)); // The target held a second already
    assertFalse(c.update(0.00, true, 3400, 3400));
    assertFalse(c.update(0.05, true, 3390, 3400));
    assertTrue(c.update(0.10, true, 2900, 3400)); // 191420 at 14.6 s fell 1900 in 0.1 s
  }

  @Test
  public void speedControlNoiseAndSpinUpAreNot() {
    WheelContact c = new WheelContact();
    assertFalse(c.update(0.00, true, 3400, 3400));
    assertFalse(c.update(0.05, true, 3250, 3400)); // Ordinary wobble
    WheelContact spinUp = new WheelContact();
    assertFalse(spinUp.update(0.00, true, 2000, 3400)); // Far below the target: still coming up
    assertFalse(spinUp.update(0.05, true, 1600, 3400));
    WheelContact overshoot = new WheelContact();
    assertFalse(overshoot.update(0.00, true, 3874, 3563));
    assertFalse(overshoot.update(0.10, true, 3413, 3563)); // Settling back after recovering
    WheelContact retarget = new WheelContact();
    assertFalse(retarget.update(0.00, true, 3600, 3600));
    assertFalse(retarget.update(0.10, true, 3200, 3200)); // The target moved down with it
  }

  @Test
  public void wheelsComingDownToANewLowerTargetAreNotATouch() {
    // 13 Nov 224556 at the rear Flower: target 3942 -> 3733 as the robot drove, wheels 3996 -> 3689
    WheelContact c = new WheelContact();
    assertFalse(c.update(17.5, true, 3942, 3942));
    assertFalse(c.update(18.49, true, 3990, 3733));
    assertFalse(c.update(18.58, true, 3996, 3747));
    assertFalse(c.update(18.78, true, 3689, 3747));
    WheelContact settled = new WheelContact(); // Even with the target long held, a peak 249 over isn't a touch
    assertFalse(settled.update(17.0, true, 3747, 3747));
    assertFalse(settled.update(18.58, true, 3996, 3747));
    assertFalse(settled.update(18.78, true, 3689, 3747));
  }

  @Test
  public void aTargetThatJustMovedIsNotHeldYet() {
    WheelContact c = new WheelContact();
    assertFalse(c.update(0.00, true, 3400, 3400));
    assertFalse(c.update(0.05, true, 3390, 3400));
    assertFalse(c.update(0.10, true, 2900, 3400));
  }

  @Test
  public void notWatchingForgetsTheWindow() {
    WheelContact c = new WheelContact();
    assertFalse(c.update(0.00, true, 3400, 3400));
    assertFalse(c.update(0.05, false, 3400, 3400));
    assertFalse(c.update(0.10, true, 2900, 3400));
  }

  @Test
  public void wheelsFollowingAFallingTargetOnTheMoveAreNotATouch() {
    // 1 Dec 135638 at 102.7 s: loading while driving at the Hive, the target sliding down and the wheels with it.
    // It read as a touch and took a ball off the count
    WheelContact c = new WheelContact();
    double[][] log = {{102.70, 3689, 3628}, {102.76, 3689, 3604}, {102.82, 3566, 3592}, {102.94, 3536, 3567},
        {103.00, 3597, 3533}, {103.06, 3566, 3495}, {103.12, 3536, 3468}, {103.24, 3413, 3431}, {103.36, 3443, 3369},
        {103.42, 3382, 3338}, {103.48, 3320, 3328}, {103.60, 3320, 3328}};
    assertFalse(c.update(101.0, false, 3690, 3690));
    for (double[] l : log) {
      assertFalse("at " + l[0], c.update(l[0], true, l[1], l[2]));
    }
    // A ball against the wheels while the target slides is still a touch: the fall is far more than the target's
    WheelContact touch = new WheelContact();
    assertFalse(touch.update(0.0, false, 3600, 3600));
    assertFalse(touch.update(1.00, true, 3600, 3600));
    assertFalse(touch.update(1.06, true, 3590, 3580));
    assertTrue(touch.update(1.12, true, 3150, 3560));
  }
}
