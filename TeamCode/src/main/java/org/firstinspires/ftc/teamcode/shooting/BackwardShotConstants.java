package org.firstinspires.ftc.teamcode.shooting;

import com.bylazar.configurables.annotations.Configurable;

/**
 * The backward shot (tools/shots/backwards-calibration.json): out of the robot's front, the other way to the cameras,
 * with the hood on its lower stop so the ball leaves over the top. Taped from the flywheel axle to the near lip with
 * the robot still, so there is no speed axis: it is only taken while the robot is nearly stopped. Editable live from
 * Panels.
 */
@Configurable
public final class BackwardShotConstants {
  private BackwardShotConstants() {}

  public static boolean BACKWARD_SHOTS_ON = true;
  // To 0.83 m, Shot Tuning's backward spots G0-G5 on the evening of 30 Nov (227 standing balls), the first tuning
  // since the backward hood became slick TPU; the points before it were for the old hood. Each point is a spot's own
  // distance and launch angle, with the RPM where it scored most:
  //   0.42 m  9 of 14 in at 3220-3300, short above and below, long from 3400
  //   0.63 m  7 of 7 in at 3140-3260; in from 3080 to 3350
  //   0.74 m  G2 and G3: 10 of 14 in at 3200-3340
  //   0.79 m  G4, the worst spot: 22 of 87 in, 10 of 27 at 3300-3380 and 3 of 33 above 3420. It never confirmed
  //   0.83 m  17 of 34 in at 3180-3260, long from 3270. The old table asked 3390 at 0.81 m
  // From 0.95 m out nothing has been shot with this hood. Those points are the old ones less the 160 rpm the old table
  // was over at 0.81-0.83 m, an estimate; TeleOp takes the backward shot only to SHOT_PICK_BACKWARD_MAX_LIP_M and
  // BACKWARD_WEDGE_MAX_LIP_M. Tune backward spots out there before raising either
  public static final double[] BACKWARD_DIST_M = {0.42, 0.63, 0.74, 0.79, 0.83, 0.95, 1.3, 1.8, 2.3};
  // 0.79 m, 1 Dec on the new flywheels (G4, 15 balls): at 96 deg it was long from 3260 and short to 3240; 2 deg
  // steeper at 93.9 it went in from 3050 to 3230, 3 of 3 at 3140. The table holds 3200, as BACKWARD_RPM_OFFSET takes
  // 60 off. The other points are not re-tuned
  public static final double[] BACKWARD_RPM = {3270, 3210, 3310, 3200, 3320, 3210, 3210, 3300, 3640};
  public static final double[] BACKWARD_HOOD_DEG = {90.1, 94.4, 95.7, 93.9, 94.1, 99, 99, 99, 99};
  // Added to every backward shot outside the tuning tools. -60 on 1 Dec: with the flywheels fitted that day backward
  // volleys went long. The table's balls left 23 rpm under their target (30 Nov, median of 227) and the one logged
  // on 1 Dec left 24 over it, now the wheels hold on the target, so 45 of this is measured and the rest a margin; the
  // window is about 80 rpm wide (0.83 m: in at 3180-3260, long from 3270)
  public static double BACKWARD_RPM_OFFSET = -60;
  // Closer than the table's first point, the first point's shot is used
  public static double BACKWARD_MIN_DIST_M = 0.35;
  public static double BACKWARD_MAX_SPEED_MPS = 0.3; // Toward or sideways

  // As AimConstants.HOODED_HEADING_TRIM_DEG, for the backward shot. 0 since 30 Nov: G0-G3 were tuned and scored at
  // 0 (it was 1.5 for the old hood). G4 and G5, out to the sides, ended at -3 to -6 and are not covered by this
  public static double BACKWARD_HEADING_TRIM_DEG = 0;
}
