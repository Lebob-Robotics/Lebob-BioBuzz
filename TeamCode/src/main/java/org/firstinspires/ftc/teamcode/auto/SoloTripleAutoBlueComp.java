package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lets Solo Triple Blue with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lets Solo Triple Blue (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class SoloTripleAutoBlueComp extends SoloTripleAutoBlue {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
