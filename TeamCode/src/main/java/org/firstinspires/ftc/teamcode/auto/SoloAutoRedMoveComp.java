package org.firstinspires.ftc.teamcode.auto;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.Alliance;

/**
 * A trial of Lets Solo Double Red: its near and far volleys shot from a slow, straight run-in to their spots, every
 * volley left soon after its last ball (SoloAuto's moving), with the venue's camera setting, then Lebob Teleop Comp.
 */
@Autonomous(name = "Lets Solo Double Red Move (Comp)", group = "Robot", preselectTeleOp = "Lebob Teleop Comp")
public class SoloAutoRedMoveComp extends SoloAuto {
  public SoloAutoRedMoveComp() {
    super(Alliance.RED, false, true);
  }

  @Override
  protected boolean compCameras() {
    return true;
  }
}
