package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lebot Pymble Blue with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lebot Pymble Blue (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class PymbleAutoBlueComp extends PymbleAutoBlue {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
