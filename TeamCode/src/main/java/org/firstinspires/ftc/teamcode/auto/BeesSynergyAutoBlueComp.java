package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lebot Bees Synergy Blue with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lebot Bees Synergy Blue (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class BeesSynergyAutoBlueComp extends BeesSynergyAutoBlue {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
