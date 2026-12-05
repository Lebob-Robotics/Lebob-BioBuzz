package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.follower.Follower;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.auto.PymbleSequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Angles;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.field.Units;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.junit.Test;

/**
 * The whole Pymble auto on a simulated robot, with {@link SynergyAutoSimTest}'s drive, volley and Flower models and
 * {@link SoloAutoSimTest}'s Garden (its 4 in by the end of the sweep). Whenever the partner tips our Cell back up, or
 * never, its centre must stay out of the Hive and our wall's Flower but taking it, off the walls once out of the
 * Garden's corner, and parked in the loading zone in time.
 *
 * <p>WRITE_PYMBLE_TRACE=1 writes two red runs to tools/solo/pymble-trace.js for the viewer there
 * ({@code node tools/solo/build.js --name pymble --mp4}).
 */
public class PymbleAutoSimTest {
  private static final double DT = 0.02;
  private static final double MAX_FORWARD_MPS = 60 * Units.M_PER_IN;
  private static final double MAX_STRAFE_MPS = 48 * Units.M_PER_IN;
  private static final double MAX_TURN_RAD_S = 5.0;
  private static final double LAG_S = 0.12;
  private static final double LOCK_GAIN = 2.5;
  private static final double FIRST_BALL_S = 0.8;
  private static final double BALL_GAP_S = 0.35;
  private static final double FLOWER_FILL_S = 0.6;

  private static final class Probe extends PymbleAuto {
    FieldPose at;
    double locked = Double.NaN;

    Probe(Alliance alliance) {
      super(alliance);
      follower = new Follower(localizer, drivetrain, Constants.algorithm());
      plan = new PymbleSequence(0);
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

  private static final class Run {
    final List<Step> steps = new ArrayList<>();
    final StringBuilder timeline = new StringBuilder();
    /** Every 2 loops: t, x, y, heading, balls shot, balls held, the step's ordinal (the alliance's own frame). */
    final List<double[]> trace = new ArrayList<>();
    /** Each ball out: t, x, y, and the aim point it went to. */
    final List<double[]> balls = new ArrayList<>();
    double shootFromS = Double.NaN;
    double parkedS = Double.NaN;
    double[] end;
    int shot;
    int picked;
  }

  private double volleySlowdown = 1;
  private double x;
  private double y;
  private double h;
  private double vForward;
  private double vLeft;
  private double omega;

  private Run run(Alliance alliance, double upAtS) {
    Probe auto = new Probe(alliance);
    double[] start = AutoField.forAlliance(SoloSequence.START, alliance);
    x = start[0];
    y = start[1];
    h = start[2];
    vForward = vLeft = omega = 0;
    Run run = new Run();
    int held = 4;
    double stepStartS = 0;
    double shootingS = 0;
    int volleyBalls = 0;
    boolean filled = false;
    Step step = auto.plan.step();
    run.steps.add(step);
    sense(auto);
    auto.plan.takeNewStep();
    auto.startStep(step);
    run.timeline.append(String.format(Locale.US, "%5.2f %s%n", 0.0, step));
    run.trace.add(new double[] {0, x, y, h, 0, held, step.ordinal()});
    int loops = 0;
    for (double t = DT; t <= 29.5; t += DT) {
      sense(auto);
      double inStepS = t - stepStartS;
      auto.plan.hive(auto.plan.watchingHive() && t >= upAtS);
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
      if (step == Step.INTAKE_WALL_FLOWER && !filled && inStepS >= FLOWER_FILL_S) {
        filled = true;
        run.picked += 4 - held;
        held = 4;
      }
      boolean arrived = auto.stepArrived(step, auto.plan.isFacingStep(), inStepS, speed);
      auto.plan.update(t, arrived, ballLeft, held == 0, false);
      if (auto.plan.takeNewStep()) {
        if (step == Step.SWEEP_GARDEN) { // The Garden's 4 in the intake by the end of the sweep
          run.picked += 4 - held;
          held = 4;
        }
        step = auto.plan.step();
        stepStartS = t;
        shootingS = 0;
        volleyBalls = 0;
        filled = false;
        run.steps.add(step);
        run.timeline.append(String.format(Locale.US, "%5.2f %s  at %.2f, %.2f%n", t, step,
            AutoField.forAlliance(new double[] {x, y, h}, alliance)[0],
            AutoField.forAlliance(new double[] {x, y, h}, alliance)[1]));
        if (step == Step.PARKED) {
          run.parkedS = t;
        }
        if (step == Step.SHOOT_GARDEN) {
          run.shootFromS = t;
        }
        auto.startStep(step);
      }
      checkBody(alliance, step, t, run);
      if (++loops % 2 == 0) {
        run.trace.add(new double[] {t, x, y, h, run.shot, held, step.ordinal()});
      }
    }
    run.end = new double[] {x, y, h};
    return run;
  }

  /** The centre clear of the Hive and our wall's Flower but taking it; the outline off the walls after the Garden. */
  private void checkBody(Alliance alliance, Step step, double t, Run run) {
    double[] red = AutoField.forAlliance(new double[] {x, y, h}, alliance);
    String where = String.format(Locale.US, "%s %s at %.2f s: %.2f, %.2f, %.0f deg", alliance, step, t, red[0],
        red[1], Math.toDegrees(red[2]));
    assertTrue("in the Hive, " + where, !(Math.abs(red[0]) < 0.75 && Math.abs(red[1]) < 0.95));
    boolean wallFlower = step.name().contains("WALL_FLOWER") || step == Step.LOWER_ARM_WALL;
    if (!wallFlower) {
      double[] k = AutoField.WALL_FLOWER_KEEP_OUT;
      assertTrue("in our wall's Flower, " + where, !(red[0] > k[0] && red[0] < k[1] && red[1] < k[2]));
    }
    // From the start and the Garden it drives off the audience wall as the Solo Auto does
    if (step.ordinal() < Step.SHOOT_GARDEN.ordinal()) {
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

  private static void assertParked(String what, Alliance alliance, Run run) {
    double[] red = AutoField.forAlliance(run.end, alliance);
    double[] zone = AutoField.LOADING_ZONE;
    boolean inZone = false;
    for (int i = 0; i <= 20; i++) {
      for (int j = 0; j <= 20; j++) {
        double along = AutoField.ROBOT_HALF_M * (i / 10.0 - 1);
        double across = AutoField.ROBOT_HALF_M * (j / 10.0 - 1);
        double px = red[0] + along * Math.cos(red[2]) - across * Math.sin(red[2]);
        double py = red[1] + along * Math.sin(red[2]) + across * Math.cos(red[2]);
        inZone |= px >= zone[0] && px <= zone[1] && py >= zone[2] && py <= zone[3];
      }
    }
    assertTrue(what + "parked at " + run.parkedS, run.parkedS <= 29.0);
    assertTrue(what + String.format(Locale.US, "ends at %.2f, %.2f, not in the loading zone", red[0], red[1]), inZone);
  }

  @Test
  public void theWholeRouteFitsAndStaysClear() {
    for (Alliance a : Alliance.values()) {
      for (double upAtS : new double[] {0, 8, 12, Double.NaN}) {
        Run run = run(a, upAtS);
        String what = String.format(Locale.US, "%s up at %.1f%n%s", a, upAtS, run.timeline);
        System.out.printf(Locale.US, "%sshot %d, picked %d, parked %.2f s%n%n", what, run.shot, run.picked,
            run.parkedS);
        assertEquals(what, 12, run.shot);
        assertParked(what, a, run);
        double expectS = Double.isNaN(upAtS) ? PymbleSequence.SHOOT_BY_S : Math.max(upAtS, run.shootFromS);
        assertEquals(what + "the Garden's volley once our Cell is up", expectS, run.shootFromS, 0.2);
      }
    }
  }

  @Test
  public void slowerVolleysSkipTheWallFlowerAndStillPark() {
    for (Alliance a : Alliance.values()) {
      for (double upAtS : new double[] {0, Double.NaN}) {
        for (int i = 0; i <= 30; i++) {
          volleySlowdown = 1 + i * 0.05;
          Run run = run(a, upAtS);
          String what = String.format(Locale.US, "%s up at %.1f volleys x%.2f%n%s", a, upAtS, volleySlowdown,
              run.timeline);
          assertParked(what, a, run);
          if (i % 10 == 0) {
            System.out.printf(Locale.US, "%s volleys x%.2f: shot %d, parked %.2f%n", a, volleySlowdown, run.shot,
                run.parkedS);
          }
        }
      }
    }
  }

  /** WRITE_PYMBLE_TRACE=1: two red runs for tools/solo ({@code node tools/solo/build.js --name pymble --mp4}). */
  @Test
  public void writesTheTrace() throws Exception {
    if (!"1".equals(System.getenv("WRITE_PYMBLE_TRACE"))) {
      return;
    }
    Alliance a = Alliance.RED;
    double tipS = 10.0;
    Run tipped = run(a, tipS);
    Run never = run(a, Double.NaN);
    Cell cell = PymbleSequence.cell(a);
    StringBuilder j = new StringBuilder();
    j.append("// Written by PymbleAutoSimTest with WRITE_PYMBLE_TRACE=1: red runs of the Pymble auto, simulated.\n");
    j.append("var SOLO_TRACE = {\n");
    j.append("\"alliance\": \"").append(a).append("\",\n");
    j.append("\"title\": \"Lebot Pymble Red: with Pymble Kids, simulated\",\n");
    j.append("\"subtitle\": \"Pedro on the simulated robot (PymbleAutoSimTest). Pymble's robot is not drawn."
        + " Black bar: intake, white dot: shooter\",\n");
    j.append("\"splitWhy\": \"the tags show our Cell up again\",\n");
    j.append("\"cellNames\": {\"").append(cell).append("\": \"our Cell\", \"").append(cell.other())
        .append("\": \"Pymble's Cell\"},\n");
    String[][] groups = {
        {"SHOOT_PRELOAD", "Preloads into our Cell (first tip)", "shoot"},
        {"FACE_GARDEN", "Garden", "garden"}, {"ONTO_GARDEN_WALL", "Garden", "garden"},
        {"SWEEP_GARDEN", "Garden", "garden"},
        {"WAIT_FOR_UP", "Wait for Pymble to tip our Cell up (15 s max)", "check"},
        {"SHOOT_GARDEN", "The Garden's 4 into our Cell", "shoot"},
        {"DRIVE_TO_WALL_FLOWER", "Wall Flower", "flower"}, {"LOWER_ARM_WALL", "Wall Flower", "flower"},
        {"INTAKE_WALL_FLOWER", "Wall Flower", "flower"}, {"BACK_FROM_WALL_FLOWER", "Wall Flower", "flower"},
        {"SHOOT_FLOWER", "The Flower's 4 into our Cell", "shoot"},
        {"DRIVE_TO_PARK", "To the park", "drive"}, {"PARKED", "Parked", "drive"}};
    j.append("\"groups\": {");
    for (int i = 0; i < groups.length; i++) {
      j.append(i == 0 ? "" : ", ").append('"').append(groups[i][0]).append("\": [\"").append(groups[i][1])
          .append("\", \"").append(groups[i][2]).append("\"]");
    }
    j.append("},\n\"detail\": {");
    for (int i = 0; i < groups.length; i++) {
      j.append(i == 0 ? "" : ", ").append('"').append(groups[i][0]).append("\": \"")
          .append(groups[i][0].toLowerCase(Locale.US).replace('_', ' ')).append('"');
    }
    j.append("},\n\"splitS\": ").append(num(tipped.shootFromS)).append(",\n");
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
        .append(spot("spot 5", PymbleSequence.shotSpot(a))).append(", ")
        .append(spot("wall Flower", AutoField.forAlliance(AutoField.WALL_FLOWER_INTAKE, a))).append(", ")
        .append(spot("park", PymbleSequence.parkSpot(a))).append("]\n},\n");
    j.append("\"runs\": [\n");
    j.append(runJson(String.format(Locale.US, "Tipped back at %.0f s", tipS), tipped)).append(",\n")
        .append(runJson("Never tipped", never)).append("\n]\n};\n");
    File module = new File("src/test").isDirectory() ? new File(".") : new File("TeamCode");
    File out = new File(module, "../tools/solo/pymble-trace.js");
    Files.write(out.toPath(), j.toString().getBytes(StandardCharsets.UTF_8));
  }

  private static String runJson(String name, Run run) {
    StringBuilder j = new StringBuilder("{\"name\": \"").append(name).append("\", \"parkedS\": ")
        .append(num(run.parkedS)).append(", \"shot\": ").append(run.shot)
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
