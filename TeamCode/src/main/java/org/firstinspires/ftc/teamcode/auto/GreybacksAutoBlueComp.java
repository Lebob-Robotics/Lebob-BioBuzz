package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lebot Greybacks Blue with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lebot Greybacks Blue (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class GreybacksAutoBlueComp extends GreybacksAutoBlue {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
