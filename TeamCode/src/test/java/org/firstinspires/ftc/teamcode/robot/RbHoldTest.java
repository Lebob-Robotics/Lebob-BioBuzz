package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import java.util.Locale;

import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.field.PoseHandoff;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

/** RB's hold on the simulated robot ({@link RobotSim}) while another robot shoves it: it stays on its spot. */
public class RbHoldTest {
  private RobotSim sim;
  private Robot robot;

  @Before
  public void setUp() {
    RobotSim.startLogger();
    sim = new RobotSim();
    robot = sim.robot;
    robot.init(true);
    robot.setAlliance(Alliance.BLUE);
    robot.setVolleyMode(true);
    for (int i = 0; i < 5; i++) {
      sim.release();
      sim.frame(robot::initLoop);
    }
    double[] start = RobotLoopTraceTest.nearCell(Alliance.BLUE, 1.6);
    robot.startAt(start[0], start[1], start[2]);
    sim.truth = start.clone();
  }

  @After
  public void tearDown() {
    RobotSim.stopLogger();
    PoseHandoff.take(System.nanoTime());
  }

  /** Runs loops with RB held (or not) and the left stick at {x, y}; returns the furthest the robot got from RB's spot. */
  private double run(int loops, boolean rb, float stickX, float stickY) {
    double worst = 0;
    for (int i = 0; i < loops; i++) {
      sim.release();
      sim.gamepad.right_bumper = rb;
      sim.gamepad.left_stick_x = stickX;
      sim.gamepad.left_stick_y = stickY;
      sim.frame(robot::periodic);
      worst = Math.max(worst, offSpot());
    }
    return worst;
  }

  private double offSpot() {
    double[] spot = robot.driveControl.holdAnchor();
    if (spot == null) {
      return 0;
    }
    FieldPose p = robot.getPose();
    return Math.hypot(p.xM - spot[0], p.yM - spot[1]);
  }

  @Test
  public void aShoveDoesNotMoveItOffTheSpotAndItComesBack() {
    assertFalse("teleop rolls free", robot.drive.isBrake());
    run(50, true, 0, 0);
    assertTrue("braked while RB holds", robot.drive.isBrake());
    // A diagonal push in the robot's frame has two wheels against it, not four: 0.7 there moved it 13-16 cm
    double[][] shoves = {{0.6, 0}, {0, -0.6}, {-0.45, 0.45}};
    for (double[] shove : shoves) {
      sim.push = shove;
      double worst = run(100, true, 0, 0);
      sim.push = null;
      double settled = run(75, true, 0, 0);
      double size = Math.hypot(shove[0], shove[1]);
      System.out.printf(Locale.US, "shove %.2f: %.3f m off the spot at most, %.3f m once let go, %.3f m after 1.5 s%n",
          size, worst, settled, offSpot());
      // Where the hold's power matches the push, and 2 cm for it to stop the robot getting there
      double balanced = DriverConstants.RB_HOLD_DEADBAND_M
          + (size - DriverConstants.RB_HOLD_MIN_POWER) / DriverConstants.RB_HOLD_POWER_PER_M;
      assertTrue(String.format(Locale.US, "shove %.2f moved it %.3f m", size, worst), worst <= balanced + 0.02);
      assertTrue(String.format(Locale.US, "%.3f m off 1.5 s after the shove", offSpot()), offSpot() <= 0.02);
    }
    run(5, false, 0, 0);
    assertFalse("rolls free again once RB is let go", robot.drive.isBrake());
  }

  @Test
  public void pressedAtFullSpeedItStopsAndSettlesOnTheSpot() {
    run(60, false, 0f, -1f);
    double worst = run(100, true, 0f, -1f);
    assertTrue(String.format(Locale.US, "%.3f m past the spot", worst), worst <= 0.10);
    assertTrue(String.format(Locale.US, "%.3f m off it after 2 s", offSpot()), offSpot() <= 0.01);
  }

  @Test
  public void theDriversStickDoesNotDriveItOffEither() {
    run(50, true, 0, 0);
    double worst = run(100, true, 1f, -1f);
    assertTrue(String.format(Locale.US, "the stick moved it %.3f m", worst), worst <= 0.02);
  }

  @Test
  public void aBrakeAlreadyOnStaysOnAfterTheHold() {
    robot.setDriveBrake(true);
    run(20, true, 0, 0);
    run(5, false, 0, 0);
    assertTrue(robot.drive.isBrake());
  }
}
