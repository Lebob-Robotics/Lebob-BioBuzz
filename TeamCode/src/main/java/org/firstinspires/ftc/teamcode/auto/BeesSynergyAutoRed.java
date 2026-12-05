package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

@Autonomous(name = "Lebot Bees Synergy Red", group = "Robot", preselectTeleOp = "Lebot Teleop")
public class BeesSynergyAutoRed extends BeesSynergyAuto {
  public BeesSynergyAutoRed() {
    super(Alliance.RED);
  }
}
