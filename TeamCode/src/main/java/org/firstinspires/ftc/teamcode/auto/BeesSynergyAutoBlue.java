package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

@Autonomous(name = "Lebot Bees Synergy Blue", group = "Robot", preselectTeleOp = "Lebot Teleop")
public class BeesSynergyAutoBlue extends BeesSynergyAuto {
  public BeesSynergyAutoBlue() {
    super(Alliance.BLUE);
  }
}
