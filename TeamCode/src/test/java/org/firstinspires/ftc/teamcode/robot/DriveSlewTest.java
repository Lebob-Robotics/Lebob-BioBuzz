package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertSame;

import org.junit.Test;

/** While aiming the drive power follows the stick at a limited rate, so the shot's lead changes no faster. */
public class DriveSlewTest {
  @Test public void thePowerMovesTowardTheStickByAtMostTheStep() {
    double[] to = {1.0, 0.0};
    assertArrayEquals(new double[] {0.1, 0.0}, DriveControl.slew(new double[] {0, 0}, to, 0.1), 1e-9);
    assertSame(to, DriveControl.slew(new double[] {0.95, 0.0}, to, 0.1)); // Within a step: the stick itself
    // Along the straight line between them, so a change of direction doesn't cut the speed on the way
    assertArrayEquals(new double[] {0.6, 0.3}, DriveControl.slew(new double[] {0.6, 0.4}, new double[] {0.6, -0.4}, 0.1),
        1e-9);
    // Letting go slows it at the same rate
    assertArrayEquals(new double[] {0.42, 0.56}, DriveControl.slew(new double[] {0.48, 0.64}, new double[] {0, 0}, 0.1),
        1e-9);
  }
}
