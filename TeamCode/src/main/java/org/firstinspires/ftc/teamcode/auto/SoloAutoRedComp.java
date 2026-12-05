package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lets Solo Double Red with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lets Solo Double Red (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class SoloAutoRedComp extends SoloAutoRed {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
