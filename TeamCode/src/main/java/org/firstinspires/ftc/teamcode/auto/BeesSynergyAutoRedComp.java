package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lebot Bees Synergy Red with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lebot Bees Synergy Red (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class BeesSynergyAutoRedComp extends BeesSynergyAutoRed {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
