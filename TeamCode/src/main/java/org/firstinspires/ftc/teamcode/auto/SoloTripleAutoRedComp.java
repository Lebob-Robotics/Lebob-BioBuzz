package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lets Solo Triple Red with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lets Solo Triple Red (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class SoloTripleAutoRedComp extends SoloTripleAutoRed {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
