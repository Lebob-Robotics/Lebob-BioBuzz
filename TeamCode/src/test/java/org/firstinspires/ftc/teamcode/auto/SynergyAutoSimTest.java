package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import com.pedropathing.follower.Follower;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

import org.firstinspires.ftc.teamcode.auto.SynergySequence.Step;
import org.firstinspires.ftc.teamcode.field.Alliance;
import org.firstinspires.ftc.teamcode.field.Angles;
import org.firstinspires.ftc.teamcode.field.Cell;
import org.firstinspires.ftc.teamcode.field.FieldPose;
import org.firstinspires.ftc.teamcode.field.Units;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.junit.Test;

/**
 * The whole synergy auto on a simulated robot: SynergyAuto's own drives and arrivals with SynergySequence, the
 * heading lock, the walls, and modelled volleys and the Flower's pickup. The drive, volley and Flower models are
 * {@link SoloAutoSimTest}'s. Whenever the partner tips the Hive, or never, it must stay out of the Hive, shoot all 8
 * and be parked before the end.
 *
 * <p>WRITE_SYNERGY_TRACE=1 writes two red runs on one timeline to tools/solo/synergy-trace.js for the viewer there
 * ({@code node tools/solo/build.js --name synergy --mp4}).
 */
public class SynergyAutoSimTest {
  private static final double DT = 0.02;
  private static final double MAX_FORWARD_MPS = 60 * Units.M_PER_IN;
  private static final double MAX_STRAFE_MPS = 48 * Units.M_PER_IN;
  private static final double MAX_TURN_RAD_S = 5.0;
  private static final double LAG_S = 0.12;
  private static final double LOCK_GAIN = 2.5;
  private static final double FIRST_BALL_S = 0.8;
  private static final double BALL_GAP_S = 0.35;
  private static final double FLOWER_FILL_S = 0.6;
  private static final int TRACE_EVERY = 2;

  private static final class Probe extends SynergyAuto {
    FieldPose at;
    double locked = Double.NaN;

    Probe(Alliance alliance) {
      super(alliance);
      follower = new Follower(localizer, drivetrain, Constants.algorithm());
      plan = new SynergySequence(0);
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
    /** Every TRACE_EVERY loops: t, x, y, heading, balls shot, balls held, the step's ordinal. */
    final List<double[]> trace = new ArrayList<>();
    /** Each ball out: t, x, y, and the aim point it went to. */
    final List<double[]> balls = new ArrayList<>();
    final StringBuilder timeline = new StringBuilder();
    double atSpotS = Double.NaN;
    double shootFromS = Double.NaN;
    double parkedS = Double.NaN;
    double[] end;
    double worstAimDeg;
    int shot;
    int picked;
  }

  /** Volley times (FIRST_BALL_S, BALL_GAP_S) multiplied by this. */
  private double volleySlowdown = 1;
  private double x;
  private double y;
  private double h;
  private double vForward;
  private double vLeft;
  private double omega;

  /** One auto from the start to 30 s. @param upAtS the tags show our Cell up from this time on; NaN for never */
  private Run run(Alliance alliance, double upAtS) {
    Probe auto = new Probe(alliance);
    double[] start = AutoField.forAlliance(CornerSequence.CORNER, alliance);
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
    auto.plan.takeNewStep(); // As BaseAuto.onPsiKitStart
    auto.startStep(step);
    run.trace.add(new double[] {0, x, y, h, 0, held, step.ordinal()});
    int loops = 0;
    for (double t = DT; t <= 30.0; t += DT) {
      sense(auto);
      double inStepS = t - stepStartS;
      auto.plan.hive(t >= upAtS);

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
          double off = Angles.normalize(h + Math.PI - Math.atan2(aim[1] - y, aim[0] - x));
          run.worstAimDeg = Math.max(run.worstAimDeg, Math.toDegrees(Math.abs(off)));
        }
      }
      if (step == Step.INTAKE_FLOWER && !filled && inStepS >= FLOWER_FILL_S) {
        filled = true;
        run.picked += 4 - held;
        held = 4;
      }
      boolean arrived = auto.stepArrived(step, auto.plan.isFacingStep(), inStepS, speed);
      // Never full: at regionals every Flower ran its dwell
      auto.plan.update(t, arrived, ballLeft, held == 0, false);
      if (auto.plan.takeNewStep()) {
        step = auto.plan.step();
        stepStartS = t;
        shootingS = 0;
        volleyBalls = 0;
        filled = false;
        run.steps.add(step);
        run.timeline.append(String.format(Locale.US, "%5.2f %s%n", t, step));
        if (step == Step.WAIT_FOR_UP) {
          run.atSpotS = t;
        }
        if (step == Step.SHOOT_PRELOAD) {
          run.shootFromS = t;
        }
        if (step == Step.PARKED) {
          run.parkedS = t;
        }
        auto.startStep(step);
      }
      String where = String.format(Locale.US, "%s %s at %.2f s: %.2f, %.2f", alliance, step, t, x, y);
      assertFalse("in the Hive, " + where, Math.abs(x) < 0.75 && Math.abs(y) < 0.95);
      if (++loops % TRACE_EVERY == 0) {
        run.trace.add(new double[] {t, x, y, h, run.shot, held, step.ordinal()});
      }
    }
    run.end = new double[] {x, y, h};
    return run;
  }

  private void sense(Probe auto) {
    double vx = vForward * Math.cos(h) - vLeft * Math.sin(h);
    double vy = vForward * Math.sin(h) + vLeft * Math.cos(h);
    auto.localizer.set(x, y, h, vx, vy, omega);
    auto.at = new FieldPose(x, y, h);
  }

  /** As SoloAutoSimTest.move: each speed lags its command, the walls stop it, a wheel's power is capped. */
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

  /** At 30 s: partly in the loading zone (PARK) and off every wall (LEAVE). */
  private static void assertParkAndLeave(String what, Alliance alliance, double[] end) {
    double[] red = AutoField.forAlliance(end, alliance);
    double[] zone = AutoField.LOADING_ZONE;
    boolean inZone = false;
    double reach = 0;
    for (int i = 0; i <= 20; i++) {
      for (int j = 0; j <= 20; j++) {
        double along = AutoField.ROBOT_HALF_M * (i / 10.0 - 1);
        double across = AutoField.ROBOT_HALF_M * (j / 10.0 - 1);
        double px = red[0] + along * Math.cos(red[2]) - across * Math.sin(red[2]);
        double py = red[1] + along * Math.sin(red[2]) + across * Math.cos(red[2]);
        inZone |= px >= zone[0] && px <= zone[1] && py >= zone[2] && py <= zone[3];
        reach = Math.max(reach, Math.max(Math.abs(px), Math.abs(py)));
      }
    }
    String where = String.format(Locale.US, "%s: ends at %.3f, %.3f, %.0f deg", what, red[0], red[1],
        Math.toDegrees(red[2]));
    assertTrue(where + ", not in the loading zone", inZone);
    assertTrue(where + ", touching a wall", reach < AutoField.FIELD_HALF_M - 0.02);
  }

  private static List<Step> shooting(List<Step> steps) {
    List<Step> s = new ArrayList<>();
    for (Step step : steps) {
      if (step.shooting) {
        s.add(step);
      }
    }
    return s;
  }

  private static void assertFullRun(String name, Alliance a, Run run) {
    String detail = name + "\n" + run.timeline;
    System.out.println(detail);
    assertEquals(detail, Arrays.asList(Step.SHOOT_PRELOAD, Step.SHOOT_FLOWER), shooting(run.steps));
    assertTrue(detail + "parked at " + run.parkedS, run.parkedS <= 28.5);
    assertEquals(detail + "picked", 4, run.picked);
    assertEquals(detail + "shot", 8, run.shot);
    assertTrue(detail + "a ball left " + run.worstAimDeg + " deg off its Cell", run.worstAimDeg <= 3);
    assertParkAndLeave(detail, a, run.end);
  }

  @Test
  public void whenThePartnerTipsTheHiveItShootsAllEightAndParks() {
    for (Alliance a : Alliance.values()) {
      for (double upAtS : new double[] {0, 3, 6, 10, 13.9}) {
        Run run = run(a, upAtS);
        assertFullRun(a + " our Cell up at " + upAtS, a, run);
        assertEquals("shoots as soon as it is there and the Cell is up", Math.max(upAtS, run.atSpotS),
            run.shootFromS, 2 * DT);
      }
    }
  }

  @Test
  public void neverTippedItShootsAllEightAnywayAndParks() {
    for (Alliance a : Alliance.values()) {
      Run run = run(a, Double.NaN);
      assertFullRun(a + " our Cell never up", a, run);
      assertEquals(SynergySequence.SHOOT_BY_S, run.shootFromS, 2 * DT);
    }
  }

  @Test
  public void slowerVolleysStillParkInTheZoneInTime() {
    double worst = 0;
    for (Alliance a : Alliance.values()) {
      for (double upAtS : new double[] {6, Double.NaN}) {
        for (int i = 0; i <= 30; i++) {
          volleySlowdown = 1 + i * 0.05;
          Run run = run(a, upAtS);
          String what = String.format(Locale.US, "%s up at %.1f volleys x%.2f%n%s", a, upAtS, volleySlowdown,
              run.timeline);
          assertTrue(what + "parked at " + run.parkedS, run.parkedS <= 28.5);
          assertParkAndLeave(what, a, run.end);
          worst = Math.max(worst, run.parkedS);
        }
      }
    }
    System.out.printf(Locale.US, "Synergy, volleys x1 to x2.5: parked by %.2f s%n", worst);
  }

  @Test
  public void writesTheTraceForTheViewer() throws Exception {
    if (!"1".equals(System.getenv("WRITE_SYNERGY_TRACE"))) {
      return;
    }
    Alliance a = Alliance.RED;
    double tipS = 6.0;
    Run tipped = run(a, tipS);
    Run never = run(a, Double.NaN);
    Cell cell = SynergySequence.cell(a);
    StringBuilder j = new StringBuilder();
    j.append("// Written by SynergyAutoSimTest with WRITE_SYNERGY_TRACE=1: red runs of the synergy auto, simulated.\n");
    j.append("var SOLO_TRACE = {\n");
    j.append("\"alliance\": \"").append(a).append("\",\n");
    j.append("\"title\": \"Lebot Synergy Red: with BotBuilders, simulated\",\n");
    j.append("\"subtitle\": \"Pedro on the simulated robot (SynergyAutoSimTest). BotBuilders' robot is not drawn."
        + " Black bar: intake, white dot: shooter\",\n");
    j.append("\"splitWhy\": \"the tags show our Cell up\",\n");
    j.append("\"cellNames\": {\"").append(cell).append("\": \"our Cell\", \"").append(cell.other())
        .append("\": \"BotBuilders' Cell\"},\n");
    j.append("\"groups\": {\"DRIVE_TO_SPOT\": [\"Out of the corner to the spot\", \"drive\"],"
        + " \"WAIT_FOR_UP\": [\"Wait for our Cell to be up\", \"check\"],"
        + " \"SHOOT_PRELOAD\": [\"Preloads into our Cell\", \"shoot\"],"
        + " \"DRIVE_TO_FLOWER\": [\"Rear Flower\", \"flower\"], \"LOWER_ARM\": [\"Rear Flower\", \"flower\"],"
        + " \"INTAKE_FLOWER\": [\"Rear Flower\", \"flower\"], \"BACK_FROM_FLOWER\": [\"Rear Flower\", \"flower\"],"
        + " \"SHOOT_FLOWER\": [\"The Flower's 4 into our Cell\", \"shoot\"],"
        + " \"DRIVE_TO_PARK\": [\"To the park\", \"drive\"], \"PARKED\": [\"Parked\", \"drive\"]},\n");
    j.append("\"detail\": {\"DRIVE_TO_SPOT\": \"out of the corner\", \"WAIT_FOR_UP\": \"waiting for our Cell\","
        + " \"SHOOT_PRELOAD\": \"shooting the preloads\", \"DRIVE_TO_FLOWER\": \"to the rear Flower\","
        + " \"LOWER_ARM\": \"arm down\", \"INTAKE_FLOWER\": \"taking the Flower\","
        + " \"BACK_FROM_FLOWER\": \"backing out\", \"SHOOT_FLOWER\": \"shooting the Flower's 4\","
        + " \"DRIVE_TO_PARK\": \"to the park\", \"PARKED\": \"parked\"},\n");
    j.append("\"splitS\": ").append(num(tipped.shootFromS)).append(",\n");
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
    j.append("\"spots\": [").append(spot("start", AutoField.forAlliance(CornerSequence.CORNER, a))).append(", ")
        .append(spot("spot 5", SynergySequence.shotSpot(a))).append(", ")
        .append(spot("rear Flower", AutoField.forAlliance(AutoField.REAR_FLOWER_INTAKE, a))).append(", ")
        .append(spot("park", SynergySequence.parkSpot(a))).append("]\n},\n");
    j.append("\"runs\": [\n");
    j.append(runJson(String.format(Locale.US, "Tipped at %.0f s", tipS), tipped)).append(",\n")
        .append(runJson("Never tipped", never)).append("\n]\n};\n");
    File module = new File("src/test").isDirectory() ? new File(".") : new File("TeamCode");
    File out = new File(module, "../tools/solo/synergy-trace.js");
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
