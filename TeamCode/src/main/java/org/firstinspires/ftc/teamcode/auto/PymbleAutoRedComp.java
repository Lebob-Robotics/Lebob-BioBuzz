package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lebot Pymble Red with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lebot Pymble Red (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class PymbleAutoRedComp extends PymbleAutoRed {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
