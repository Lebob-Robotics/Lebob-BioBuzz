package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

/** With a partner that tips the Hive our way first: BotBuilders. */
@Autonomous(name = "Lebot Synergy Blue", group = "Robot", preselectTeleOp = "Lebot Teleop")
public class SynergyAutoBlue extends SynergyAuto {
  public SynergyAutoBlue() {
    super(Alliance.BLUE);
  }
}
