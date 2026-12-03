package org.firstinspires.ftc.teamcode.opmodes.check;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.hardware.HardwareNames;
import org.firstinspires.ftc.teamcode.hardware.OptionalHardware;
import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;

/**
 * Finds the Pollen ramp's two positions, in the pulse the Hub sends (us). Nothing is sent until START and then X:
 * the servo is limp until then, so the ramp can be put by hand near where the first pulse will take it. X sends the
 * middle, {@link #START_US}; D-pad up and down then move it 10 us, the bumpers 50 us, within the servo's
 * {@link RampSubsystem#PWM_LOWER_US}-{@link RampSubsystem#PWM_UPPER_US}. B marks the pulse now as stowed and A as
 * deployed; Y goes from one mark to the other, to see the ramp do it. The two marks are what RampSubsystem needs.
 */
@TeleOp(name = "Ramp Servo Check", group = "Test")
public class RampServoCheck extends OpMode {
  static final double START_US = 1500;
  private Servo servo;
  private double us = Double.NaN; // NaN until X: nothing sent yet
  private double stowedUs = Double.NaN;
  private double deployedUs = Double.NaN;
  private boolean atDeployed = false;
  private boolean wasUp, wasDown, wasLb, wasRb, wasA, wasB, wasX, wasY;

  @Override
  public void init() {
    servo = OptionalHardware.find(hardwareMap, Servo.class, HardwareNames.RAMP_SERVO);
    RampSubsystem.widenRange(servo);
  }

  @Override
  public void init_loop() {
    telemetry.addLine("Nothing is sent to the servo yet. START, then X sends " + (int) START_US + " us");
  }

  private void send(double pulseUs) {
    us = Math.max(RampSubsystem.PWM_LOWER_US, Math.min(RampSubsystem.PWM_UPPER_US, pulseUs));
    servo.setPosition((us - RampSubsystem.PWM_LOWER_US) / (RampSubsystem.PWM_UPPER_US - RampSubsystem.PWM_LOWER_US));
  }

  @Override
  public void loop() {
    if (servo == null) {
      telemetry.addLine("No " + HardwareNames.RAMP_SERVO + " in the robot configuration");
      telemetry.addLine("Add a Servo named " + HardwareNames.RAMP_SERVO + " on Expansion Hub servo port 1");
      return;
    }
    if (Double.isNaN(us)) {
      if (gamepad1.x) {
        send(START_US);
      }
      wasX = gamepad1.x;
      telemetry.addLine("Servo limp. Hands clear, then X sends " + (int) START_US + " us (the middle)");
      return;
    }
    double next = us;
    if (gamepad1.dpad_up && !wasUp) next = us + 10;
    if (gamepad1.dpad_down && !wasDown) next = us - 10;
    if (gamepad1.right_bumper && !wasRb) next = us + 50;
    if (gamepad1.left_bumper && !wasLb) next = us - 50;
    if (gamepad1.b && !wasB) stowedUs = us;
    if (gamepad1.a && !wasA) deployedUs = us;
    if (gamepad1.y && !wasY && !Double.isNaN(stowedUs) && !Double.isNaN(deployedUs)) {
      atDeployed = !atDeployed;
      next = atDeployed ? deployedUs : stowedUs;
    }
    wasUp = gamepad1.dpad_up;
    wasDown = gamepad1.dpad_down;
    wasLb = gamepad1.left_bumper;
    wasRb = gamepad1.right_bumper;
    wasA = gamepad1.a;
    wasB = gamepad1.b;
    wasY = gamepad1.y;
    if (next != us) {
      send(next);
    }
    telemetry.addData("Pulse", "%.0f us", us);
    telemetry.addData("STOWED marked (B)", Double.isNaN(stowedUs) ? "not yet" : String.format("%.0f us", stowedUs));
    telemetry.addData("DEPLOYED marked (A)", Double.isNaN(deployedUs) ? "not yet" : String.format("%.0f us", deployedUs));
    telemetry.addLine("D-pad up/down 10 us, bumpers 50 us");
    telemetry.addLine("B marks stowed, A marks deployed, Y goes between the marks");
  }
}
