package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

/** With a partner that tips the Hive our way first: BotBuilders. */
@Autonomous(name = "Lebot Synergy Red", group = "Robot", preselectTeleOp = "Lebot Teleop")
public class SynergyAutoRed extends SynergyAuto {
  public SynergyAutoRed() {
    super(Alliance.RED);
  }
}
