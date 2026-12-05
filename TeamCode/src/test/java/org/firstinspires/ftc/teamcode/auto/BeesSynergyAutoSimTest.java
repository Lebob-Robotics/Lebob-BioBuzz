package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.follower.Follower;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.auto.BeesSynergySequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Angles;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.field.Units;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.junit.Test;

/**
 * The whole Bees synergy auto on a simulated robot, with {@link PymbleAutoSimTest}'s drive, volley and Garden models:
 * the 4 preloads shot from spot 5, the Garden's 4 taken and kept, and the robot stopped back on spot 5 facing away
 * from the Cell, its centre out of the Hive throughout and its outline off the walls there.
 *
 * <p>WRITE_BEES_TRACE=1 writes a red run to tools/solo/bees-trace.js for the viewer there
 * ({@code node tools/solo/build.js --name bees --mp4}).
 */
public class BeesSynergyAutoSimTest {
  private static final double DT = 0.02;
  private static final double MAX_FORWARD_MPS = 60 * Units.M_PER_IN;
  private static final double MAX_STRAFE_MPS = 48 * Units.M_PER_IN;
  private static final double MAX_TURN_RAD_S = 5.0;
  private static final double LAG_S = 0.12;
  private static final double LOCK_GAIN = 2.5;
  private static final double FIRST_BALL_S = 0.8;
  private static final double BALL_GAP_S = 0.35;
  private static final int PRELOADS = 4;

  private static final class Probe extends BeesSynergyAuto {
    FieldPose at;
    double locked = Double.NaN;

    Probe(Alliance alliance) {
      super(alliance);
      follower = new Follower(localizer, drivetrain, Constants.algorithm());
      plan = new BeesSynergySequence(0);
    }

    @Override
    protected FieldPose pose() {
      return at;
    }

    @Override
    protected void lockHeading(double headingRad) {
      locked = headingRad;
    }
  }

  private double volleySlowdown = 1;
  private double x;
  private double y;
  private double h;
  private double vForward;
  private double vLeft;
  private double omega;

  private static final class Run {
    final StringBuilder timeline = new StringBuilder();
    /** Every 2 loops: t, x, y, heading, balls shot, balls held, the step's ordinal (the alliance's own frame). */
    final List<double[]> trace = new ArrayList<>();
    /** Each ball out: t, x, y, and the aim point it went to. */
    final List<double[]> balls = new ArrayList<>();
    double stoppedS = Double.NaN;
    int shot;
    int held;
    boolean shotAfterPreloads;
    double[] end;
  }

  private Run run(Alliance alliance) {
    Probe auto = new Probe(alliance);
    double[] start = AutoField.forAlliance(SoloSequence.START, alliance);
    x = start[0];
    y = start[1];
    h = start[2];
    vForward = vLeft = omega = 0;
    Run run = new Run();
    int held = PRELOADS;
    double stepStartS = 0;
    double shootingS = 0;
    int volleyBalls = 0;
    Step step = auto.plan.step();
    sense(auto);
    auto.plan.takeNewStep();
    auto.startStep(step);
    run.trace.add(new double[] {0, x, y, h, 0, held, step.ordinal()});
    int loops = 0;
    for (double t = DT; t <= BaseAuto.STOP_ALL_S; t += DT) {
      sense(auto);
      double inStepS = t - stepStartS;
      double px = x;
      double py = y;
      auto.follower.update(DT);
      double[] p = auto.drivetrain.powers().clone();
      if (!Double.isNaN(auto.locked)) {
        p[2] = Math.max(-1, Math.min(1, LOCK_GAIN * Angles.normalize(auto.locked - h)));
      }
      move(p);
      double speed = Math.hypot(x - px, y - py) / DT;
      boolean ballLeft = false;
      if (auto.plan.shoot(t)) {
        run.shotAfterPreloads |= step != Step.SHOOT_PRELOAD;
        shootingS += DT;
        if (held > 0 && shootingS >= (FIRST_BALL_S + volleyBalls * BALL_GAP_S) * volleySlowdown) {
          held--;
          volleyBalls++;
          run.shot++;
          ballLeft = true;
          double[] aim = AutoField.autoAimPoint(alliance, auto.aimCell());
          run.balls.add(new double[] {t, x, y, aim[0], aim[1]});
        }
      }
      boolean arrived = auto.stepArrived(step, auto.plan.isFacingStep(), inStepS, speed);
      auto.plan.update(t, arrived, ballLeft, held == 0, false);
      if (auto.plan.takeNewStep()) {
        if (step == Step.SWEEP_GARDEN) { // The Garden's 4 in the intake by the end of the sweep
          held = 4;
        }
        step = auto.plan.step();
        stepStartS = t;
        shootingS = 0;
        volleyBalls = 0;
        double[] red = AutoField.forAlliance(new double[] {x, y, h}, alliance);
        run.timeline.append(String.format(Locale.US, "%5.2f %s  at %.2f, %.2f%n", t, step, red[0], red[1]));
        if (step == Step.STOPPED) {
          run.stoppedS = t;
        }
        auto.startStep(step);
      }
      checkBody(alliance, step, t);
      if (++loops % 2 == 0) {
        run.trace.add(new double[] {t, x, y, h, run.shot, held, step.ordinal()});
      }
    }
    run.held = held;
    run.end = new double[] {x, y, h};
    return run;
  }

  /** The centre clear of the Hive; the outline off the walls once stopped on the spot. */
  private void checkBody(Alliance alliance, Step step, double t) {
    double[] red = AutoField.forAlliance(new double[] {x, y, h}, alliance);
    String where = String.format(Locale.US, "%s %s at %.2f s: %.2f, %.2f, %.0f deg", alliance, step, t, red[0],
        red[1], Math.toDegrees(red[2]));
    assertTrue("in the Hive, " + where, !(Math.abs(red[0]) < 0.75 && Math.abs(red[1]) < 0.95));
    // It starts the drive back against the audience wall in the Garden's corner, as the Pymble auto does
    if (step != Step.STOPPED) {
      return;
    }
    double r = AutoField.ROBOT_HALF_M;
    for (int i = 0; i <= 20; i++) {
      for (int j = 0; j <= 20; j++) {
        if (i != 0 && i != 20 && j != 0 && j != 20) {
          continue;
        }
        double along = r * (i / 10.0 - 1);
        double across = r * (j / 10.0 - 1);
        double bx = red[0] + along * Math.cos(red[2]) - across * Math.sin(red[2]);
        double by = red[1] + along * Math.sin(red[2]) + across * Math.cos(red[2]);
        assertTrue("touches a wall, " + where, Math.abs(bx) < AutoField.FIELD_HALF_M - 0.005
            && Math.abs(by) < AutoField.FIELD_HALF_M - 0.005);
      }
    }
  }

  private void sense(Probe auto) {
    double vx = vForward * Math.cos(h) - vLeft * Math.sin(h);
    double vy = vForward * Math.sin(h) + vLeft * Math.cos(h);
    auto.localizer.set(x, y, h, vx, vy, omega);
    auto.at = new FieldPose(x, y, h);
  }

  private void move(double[] p) {
    double sum = Math.abs(p[0]) + Math.abs(p[1]) + Math.abs(p[2]);
    double k = sum > 1 ? 1 / sum : 1;
    double a = DT / LAG_S;
    vForward += (p[0] * k * MAX_FORWARD_MPS - vForward) * a;
    vLeft += (p[1] * k * MAX_STRAFE_MPS - vLeft) * a;
    omega += (p[2] * k * MAX_TURN_RAD_S - omega) * a;
    x += (vForward * Math.cos(h) - vLeft * Math.sin(h)) * DT;
    y += (vForward * Math.sin(h) + vLeft * Math.cos(h)) * DT;
    x = Math.max(-AutoField.AT_WALL_M, Math.min(AutoField.AT_WALL_M, x));
    y = Math.max(-AutoField.AT_WALL_M, Math.min(AutoField.AT_WALL_M, y));
    h = Angles.normalize(h + omega * DT);
  }

  private void assertStoppedOnTheSpot(String what, Alliance alliance, Run run) {
    assertFalse(what + "shot after the preloads", run.shotAfterPreloads);
    assertEquals(what + "the Garden's 4 kept", 4, run.held);
    assertTrue(what + "stopped at " + run.stoppedS, run.stoppedS <= 29.0);
    double[] spot = BeesSynergySequence.shotSpot(alliance);
    double off = Math.hypot(run.end[0] - spot[0], run.end[1] - spot[1]);
    assertTrue(what + String.format(Locale.US, "ends %.3f m off the spot", off), off <= 0.05);
    double turned = Math.abs(Angles.normalize(run.end[2] - spot[2]));
    assertTrue(what + String.format(Locale.US, "ends %.1f deg off the spot's heading", Math.toDegrees(turned)),
        turned <= Math.toRadians(3));
  }

  @Test
  public void shootsThePreloadsTakesTheGardenAndStopsOnSpot5() {
    for (Alliance a : Alliance.values()) {
      Run run = run(a);
      String what = String.format(Locale.US, "%s%n%s", a, run.timeline);
      System.out.printf(Locale.US, "%sstopped on the spot at %.2f s%n%n", what, run.stoppedS);
      assertEquals(what, PRELOADS, run.shot);
      assertStoppedOnTheSpot(what, a, run);
    }
  }

  /** Past about twice as slow, AutoSequence.VOLLEY_WAIT_S ends the preloads' volley with a ball still in. */
  @Test
  public void slowerVolleysStillStopOnTheSpot() {
    for (Alliance a : Alliance.values()) {
      for (int i = 0; i <= 30; i++) {
        volleySlowdown = 1 + i * 0.05;
        Run run = run(a);
        assertStoppedOnTheSpot(String.format(Locale.US, "%s volleys x%.2f%n%s", a, volleySlowdown, run.timeline), a,
            run);
      }
    }
  }

  /** WRITE_BEES_TRACE=1: a red run for tools/solo ({@code node tools/solo/build.js --name bees --mp4}). */
  @Test
  public void writesTheTrace() throws Exception {
    if (!"1".equals(System.getenv("WRITE_BEES_TRACE"))) {
      return;
    }
    Alliance a = Alliance.RED;
    Run run = run(a);
    Cell cell = BeesSynergySequence.cell(a);
    StringBuilder j = new StringBuilder();
    j.append("// Written by BeesSynergyAutoSimTest with WRITE_BEES_TRACE=1: a red run of the Bees synergy auto,"
        + " simulated.\n");
    j.append("var SOLO_TRACE = {\n");
    j.append("\"alliance\": \"").append(a).append("\",\n");
    j.append("\"title\": \"Lebot Bees Synergy Red, simulated\",\n");
    j.append("\"subtitle\": \"Pedro on the simulated robot (BeesSynergyAutoSimTest). No park: it stops on spot 5."
        + " Black bar: intake, white dot: shooter\",\n");
    j.append("\"endLabel\": \"stopped\",\n");
    j.append("\"cellNames\": {\"").append(cell).append("\": \"our Cell\", \"").append(cell.other())
        .append("\": \"other Cell\"},\n");
    String[][] groups = {
        {"SHOOT_PRELOAD", "Preloads into our Cell from spot 5", "shoot", "shooting the preloads"},
        {"FACE_GARDEN", "Garden", "garden", "turning to the Garden"},
        {"ONTO_GARDEN_WALL", "Garden", "garden", "onto the wall"},
        {"SWEEP_GARDEN", "Garden", "garden", "sweeping the Garden"},
        {"DRIVE_TO_SPOT", "Back to spot 5", "drive", "to spot 5"},
        {"STOPPED", "Stopped on spot 5, the Garden's 4 held", "drive", "stopped, 4 held"}};
    j.append("\"groups\": {");
    for (int i = 0; i < groups.length; i++) {
      j.append(i == 0 ? "" : ", ").append('"').append(groups[i][0]).append("\": [\"").append(groups[i][1])
          .append("\", \"").append(groups[i][2]).append("\"]");
    }
    j.append("},\n\"detail\": {");
    for (int i = 0; i < groups.length; i++) {
      j.append(i == 0 ? "" : ", ").append('"').append(groups[i][0]).append("\": \"").append(groups[i][3]).append('"');
    }
    j.append("},\n\"splitS\": 0,\n");
    j.append("\"steps\": [");
    for (Step s : Step.values()) {
      j.append(s.ordinal() == 0 ? "" : ", ").append('"').append(s).append('"');
    }
    j.append("],\n\"field\": {\n");
    j.append("\"half\": ").append(num(AutoField.FIELD_HALF_M)).append(", \"robotHalf\": ")
        .append(num(AutoField.ROBOT_HALF_M)).append(",\n");
    j.append("\"cells\": {");
    for (Cell c : Cell.values()) {
      double[] p = AutoField.autoAimPoint(a, c);
      j.append(c.ordinal() == 0 ? "" : ", ").append('"').append(c).append("\": [").append(num(p[0])).append(", ")
          .append(num(p[1])).append("]");
    }
    j.append("},\n\"nearCell\": \"").append(cell).append("\",\n");
    j.append("\"spots\": [").append(spot("start", AutoField.forAlliance(SoloSequence.START, a))).append(", ")
        .append(spot("spot 5", BeesSynergySequence.shotSpot(a))).append("]\n},\n");
    j.append("\"runs\": [\n").append(runJson("Bees Synergy", run)).append("\n]\n};\n");
    File module = new File("src/test").isDirectory() ? new File(".") : new File("TeamCode");
    File out = new File(module, "../tools/solo/bees-trace.js");
    Files.write(out.toPath(), j.toString().getBytes(StandardCharsets.UTF_8));
  }

  private static String runJson(String name, Run run) {
    StringBuilder j = new StringBuilder("{\"name\": \"").append(name).append("\", \"parkedS\": ")
        .append(num(run.stoppedS)).append(", \"shot\": ").append(run.shot)
        .append(", \"parent\": -1, \"branchS\": 0, \"why\": \"\", \"mark\": \"\"");
    j.append(",\n\"trace\": [");
    for (int i = 0; i < run.trace.size(); i++) {
      double[] r = run.trace.get(i);
      j.append(i == 0 ? "" : ",").append(i % 8 == 0 ? "\n" : "").append(String.format(Locale.US,
          "[%.2f,%.3f,%.3f,%.3f,%d,%d,%d]", r[0], r[1], r[2], r[3], (int) r[4], (int) r[5], (int) r[6]));
    }
    j.append("],\n\"balls\": [");
    for (int i = 0; i < run.balls.size(); i++) {
      double[] b = run.balls.get(i);
      j.append(i == 0 ? "" : ",").append(String.format(Locale.US, "[%.2f,%.3f,%.3f,%.3f,%.3f]", b[0], b[1], b[2],
          b[3], b[4]));
    }
    return j.append("]}").toString();
  }

  private static String spot(String name, double[] p) {
    return String.format(Locale.US, "{\"name\": \"%s\", \"x\": %.3f, \"y\": %.3f, \"h\": %.3f}", name, p[0], p[1],
        p[2]);
  }

  private static String num(double v) {
    return String.format(Locale.US, "%.3f", v);
  }
}
