package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

/** With a partner that tips the Hive our way: Greybacks. */
@Autonomous(name = "Lebot Greybacks Red", group = "Robot", preselectTeleOp = "Lebot Teleop")
public class GreybacksAutoRed extends GreybacksAuto {
  public GreybacksAutoRed() {
    super(Alliance.RED);
  }
}
