package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lebot Greybacks Red with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lebot Greybacks Red (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class GreybacksAutoRedComp extends GreybacksAutoRed {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
