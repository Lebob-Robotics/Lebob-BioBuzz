package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lets Solo Double Blue with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lets Solo Double Blue (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class SoloAutoBlueComp extends SoloAutoBlue {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
