package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Lebot Synergy Blue with the venue's camera setting, then Lebob Teleop Comp. */
@Autonomous(name = "Lebot Synergy Blue (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class SynergyAutoBlueComp extends SynergyAutoBlue {
  @Override
  protected boolean compCameras() {
    return true;
  }
}
