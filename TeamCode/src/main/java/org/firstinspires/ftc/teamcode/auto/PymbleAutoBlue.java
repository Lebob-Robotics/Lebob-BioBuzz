package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

/** With a partner that tips the Hive back after our preloads: Pymble Kids. */
@Autonomous(name = "Lebot Pymble Blue", group = "Robot", preselectTeleOp = "Lebot Teleop")
public class PymbleAutoBlue extends PymbleAuto {
  public PymbleAutoBlue() {
    super(Alliance.BLUE);
  }
}
