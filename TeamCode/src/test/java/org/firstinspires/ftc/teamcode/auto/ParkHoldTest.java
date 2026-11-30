package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.junit.Test;

public class ParkHoldTest {
  private static final double[] STILL = {0, 0, 0};
  private static final double[] SPOT = AutoField.EDGE_PARK;

  private static FieldPose at(double dx, double dy) {
    return new FieldPose(SPOT[0] + dx, SPOT[1] + dy, SPOT[2]);
  }

  @Test
  public void standsStillOnTheSpot() {
    assertArrayEquals(new double[] {0, 0, 0}, ParkHold.powers(at(0.01, 0.0), STILL, SPOT[0], SPOT[1]), 1e-12);
  }

  @Test
  public void pushedOffItDrivesBackAtFullPower() {
    // Pushed 25 cm up the field (+y), intake to our wall (-90 degrees): back is forward for the robot
    double[] p = ParkHold.powers(at(0.0, 0.25), STILL, SPOT[0], SPOT[1]);
    assertEquals(1.0, p[0], 1e-9);
    assertEquals(0.0, p[1], 1e-9);
    assertEquals("the heading lock turns it", 0.0, p[2], 1e-12);
    // Pushed along the wall toward the audience (+x): back is to the robot's right
    double[] side = ParkHold.powers(at(0.25, 0.0), STILL, SPOT[0], SPOT[1]);
    assertEquals(0.0, side[0], 1e-9);
    assertEquals(-1.0, side[1], 1e-9);
  }

  @Test
  public void aSmallPushStillMovesIt() {
    // Pedro's hold asked for 0.03 at 2 cm, which the robot does not move on
    double[] p = ParkHold.powers(at(0.0, 0.03), STILL, SPOT[0], SPOT[1]);
    assertTrue(p[0] >= ParkHold.MIN_POWER);
  }

  @Test
  public void comingBackFastItBrakesBeforeTheSpot() {
    // 5 cm short at 1 m/s toward the spot, and so toward our wall
    double[] p = ParkHold.powers(at(0.0, 0.05), new double[] {0, -1.0, 0}, SPOT[0], SPOT[1]);
    assertTrue("backward power: " + p[0], p[0] < 0);
  }
}
