package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.opmodes.LebotOpMode;
import org.firstinspires.ftc.teamcode.opmodes.Main;
import org.firstinspires.ftc.teamcode.robot.DriverConstants;
import org.firstinspires.ftc.teamcode.subsystems.FeederSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.FeederSubsystem.FeederState;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem.IndexerState;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem.IntakeState;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem.ShooterState;
import org.firstinspires.ftc.teamcode.tuning.Buttons;
import org.firstinspires.ftc.teamcode.tuning.Buttons.Button;
import org.psilynx.psikit.core.Logger;

/**
 * Runs the whole ball path flat out from START, to test the intake: the intake at full power, every indexer roller
 * and the feeder at full power, and the flywheels at Lebot Teleop's Y (wall shot) speed, so a ball taken in goes
 * straight through and out. The robot doesn't drive and the hood stays where it is. POINT THE SHOOTER AT A NET.
 *
 * <p>Gamepad 1:
 * <ul>
 *   <li>B: stop everything. A: run again.</li>
 *   <li>X: the feeder holds the balls back instead of feeding them (and back again), to fill the robot.</li>
 * </ul>
 */
@TeleOp(name = "Intake Testing", group = "Tuning")
public class IntakeTesting extends LebotOpMode {
  private final Buttons buttons = new Buttons();
  private IntakeSubsystem intake;
  private IndexerSubsystem indexer;
  private FeederSubsystem feeder;
  private ShooterSubsystem shooter;
  private boolean running;
  private boolean feeding = true;

  @Override
  protected void onPsiKitConfigureLogging() {
    Main.configureLogging();
    Logger.recordMetadata("OpMode", "Intake Testing");
  }

  @Override
  protected void onPsiKitInit() {
    CommandScheduler.getInstance().reset();
    shooter = new ShooterSubsystem(hardwareMap);
    feeder = new FeederSubsystem(hardwareMap);
    indexer = new IndexerSubsystem(hardwareMap);
    intake = new IntakeSubsystem(hardwareMap);
    apply();
  }

  @Override
  protected void onPsiKitInitLoop() {
    telemetry.addLine("INTAKE TESTING: START runs the intake, the indexer, the feeder and the flywheels flat out.");
    telemetry.addLine("POINT THE SHOOTER AT A NET.");
    telemetry.update();
  }

  @Override
  protected void onPsiKitStart() {
    running = true;
  }

  @Override
  protected void onPsiKitLoop() {
    buttons.update(gamepad1);
    if (buttons.pressed(Button.B)) { running = false; }
    if (buttons.pressed(Button.A)) { running = true; }
    if (buttons.pressed(Button.X)) { feeding = !feeding; }
    apply();
    CommandScheduler.getInstance().run();

    telemetry.addData("Running", running ? "YES (B stops)" : "no (A runs)");
    telemetry.addData("Feeder", feeding ? "feeding (X holds the balls back)" : "HOLDING the balls back (X feeds)");
    telemetry.addData("Flywheels", "%.0f of %.0f rpm", shooter.getRpm(), running ? DriverConstants.WALL_SHOT_RPM : 0);
    telemetry.addData("Intake", "%.1f A, load %.0f%%, %s", intake.getAmps(), 100 * intake.getLoadFraction(),
        intake.getOverloadStatus());
    telemetry.addData("Beams", "top %s, bottom %s", intake.isTopBroken() ? "BALL" : "clear",
        intake.isBottomBroken() ? "BALL" : "clear");
    telemetry.addData("Battery", "%.2f V", batteryVolts());
    telemetry.update();
  }

  @Override
  protected void onPsiKitStop() {
    running = false;
    apply();
  }

  /** Everything at full power while running, everything off otherwise. */
  private void apply() {
    if (!running) {
      intake.setIntakeState(IntakeState.STOP);
      indexer.setIndexerState(IndexerState.STOP);
      feeder.setFeederState(FeederState.STOP);
      shooter.setShooterState(ShooterState.STOP);
      return;
    }
    intake.setIntakePower(1.0);
    intake.setIntakeState(IntakeState.INTAKE);
    indexer.setIndexerState(IndexerState.FEED, 1.0);
    feeder.setFeederState(feeding ? FeederState.FEED : FeederState.HOLD, 1.0);
    shooter.setBatteryVolts(batteryVolts()); // For the hold add, as the robot's battery monitor does elsewhere
    shooter.setShooterState(ShooterState.AIM);
    shooter.setTargetRpm(DriverConstants.WALL_SHOT_RPM);
  }

  private double batteryVolts() {
    double lowest = Double.NaN;
    for (VoltageSensor s : hardwareMap.voltageSensor) {
      double v = s.getVoltage();
      if (v > 0 && !(v >= lowest)) {
        lowest = v;
      }
    }
    return lowest;
  }
}
