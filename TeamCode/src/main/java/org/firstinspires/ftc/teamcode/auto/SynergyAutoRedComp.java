package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lebot Synergy Red with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lebot Synergy Red (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class SynergyAutoRedComp extends SynergyAutoRed {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
