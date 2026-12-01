# Data

Measurements that TeamCode's constants and shot tables were fitted to. The robot never reads these copies: the
Hub keeps its own under `/sdcard/FIRST/`.

## calibration/2026-11-07/

The tuning OpModes' CSVs as pulled from the Hub on 7 Nov. Session ids read `19700101_...` because the Hub's clock
resets each boot.

| File | Written by | Read by |
|---|---|---|
| `ShotTuning.csv` | Shot Tuning, first format | nothing now; kept for the history |
| `ShotTuning_v2.csv` | Shot Tuning (`/sdcard/FIRST/ShotTuning_v2.csv`) | `tools/analysis/tuning_report.py`, `tuning_to_fit.py`; SOTM Tuning reads the Hub's copy for its standing shots |
| `SotmTuning.csv` | SOTM Tuning (`/sdcard/FIRST/SotmTuning.csv`) | `tools/analysis/sotm_report.py` |
| `SpecialShot.csv` | Special Shot Calibration | nothing: a header and one row from a test run |

## calibration/2026-11-29/

`ShotTuning_v2.csv` as pulled from the Hub on 29 Nov, with the whole `19700101_085918` session: every front spot and
backward G0-G4 finished. Shot 364 on is the 29 Nov re-tune of front G5: 3370 rpm, scored from launch 56.0 to 70.5 deg,
middle 63.3 (the table's start was 63.5), 12/12 marked in at the middle. The unit tests read the same file as
`TeamCode/src/test/resources/tuning/ShotTuning_v2_20261129.csv`.

## volley/

`VolleyTuning_v3_2026-11-15.csv` is Volley Tuning's CSV as it stood at regionals on 15 Nov. Lebot Teleop and the
autos shoot the spots it confirms, so the Hub must have it as `/sdcard/FIRST/VolleyTuning_v3.csv`:

```
adb push data/volley/VolleyTuning_v3_2026-11-15.csv /sdcard/FIRST/VolleyTuning_v3.csv
```

The unit tests read the same file as `TeamCode/src/test/resources/volley/VolleyTuning_20261115.csv`.

`VolleyTuning_v3_2026-11-29.csv` is the Hub's CSV after the 29 Nov sessions (`20261129_114027`, `_114456`,
`_115950`): spot 7 and spot 12 only, 83 volleys. Both beam breaks read clear the whole time (BeamBreakT stopped
changing at about 11:30, BeamBreakB all day), so the wedged-ball unjam never ran and balls 3-4 often stalled on the
early rollers: 191 of the 412 ball rows are UNSEEN. Of the balls fired, spot 7 went 42/75 IN and spot 12 72/146. Treat these
sessions as a stalled feed, not as a tuning result. The Hub copy is backed up as
`/sdcard/FIRST/VolleyTuning_v3_backup_20261129.csv`.

`VolleyTuning_v3_2026-11-30.csv` is the Hub's CSV after the 30 Nov session (`20261130_150114`, 188 ball rows), with
both beam breaks back on: spots 7, 8, 9 and 12. Read as the robot reads it, spot 12 is newly confirmed (feed 0.8,
trims +1.0 first and +2.5 later, 60% in) and spot 9 stays confirmed at the same settings (78% in, was 86%). Spots 7
and 8 are still not confirmed: several of their volleys ended with a ball left in the robot and were skipped with
Circle, which saves them unseen. The Hub copy is backed up as `/sdcard/FIRST/VolleyTuning_v3_backup_20261130.csv`,
and the unit tests read the same file as `TeamCode/src/test/resources/volley/VolleyTuning_20261130.csv`. The
session's log is `VolleyTuning_log_20261130_150115_032.rlog` (39 MB, in `sotm-tools/logs`, not in git).

`VolleyTuning_v3_2026-11-30_evening_raw.csv` is the Hub's CSV as pulled at 17:50 on 30 Nov, after the backward
sessions (`20261130_172050`, `_172906`: B1 40 balls, B2 52, B3 320, B4 80) and three short ones at spot 6
(`_154215`, `_154817`, `_155445`, 32 balls). Every backward ball in it, 15 Nov's too, was fired at the backward
table's RPM whatever its `trimDeg` says: the trim reached the wheels only while they spun up, not while the volley
was aimed (fixed in `ShooterControl.shotRpm`). The log `VolleyTuning_log_20261130_172906_287.rlog` shows the target
at 3237-3252 rpm at B3 through trims from -4.0 to +0.3. So these rows say how the table's RPM scores, not which trim
does: first balls 35 in of 120, balls 2-4 211 in of 351, against 92% for the confirmed hooded spots.
`BackwardShotConstants.BACKWARD_RPM` and `VolleyConstants.VOLLEY_BACKWARD_*_TRIM_DEG` were refitted to them.

`VolleyTuning_v3_2026-11-30_evening.csv` is the same file without the backward spots' rows (spots 13-16, 576 rows),
which is what the Hub has now: replayed, those rows would confirm trims that were never fired. The Hub's copy from
before is `/sdcard/FIRST/VolleyTuning_v3_backup_20261130_backward.csv`. The unit tests read it as
`TeamCode/src/test/resources/volley/VolleyTuning_20261130b.csv`.

`VolleyTuning_v3_2026-11-30_night.csv` is the Hub's CSV at 19:03 that night, with the backward volleys fired once
the trim reached the wheels: B4 260 rows (`20261130_180435`) and B3 160 (`_184625`, `_185614`). Their trims are
against the backward table of the time, which changed again afterwards, so the Hub's file is back to
`VolleyTuning_v3_2026-11-30_evening.csv` and its copy from before is
`/sdcard/FIRST/VolleyTuning_v3_backup_20261130_night.csv`.

## calibration/2026-11-30/

`ShotTuning_v2.csv` and `SotmTuning.csv` as pulled from the Hub on 30 Nov. `ShotTuning_v2.csv` is the 29 Nov copy
plus session `20261129_105521`: 232 rows of hooded balls at G0-G4 and G6 from 29 Nov (the shot table has not been
refitted to them), then 444 rows from 19:07 to 19:30 on 30 Nov, the backward spots G0-G5 on the slick TPU backward
hood, 227 standing balls. G0-G3 and G5 finished; G4 took 101 balls and never confirmed. `BackwardShotConstants` is
set from these and nothing older. `SotmTuning.csv` is the 7 Nov copy plus two rows from 29 Nov.

## calibration/2026-12-01/

`ShotTuning_v2.csv` as pulled from the Hub at 11:20 on 1 Dec (the Hub keeps the same file as
`ShotTuning_v2_backup_20261201.csv`). Session `20261129_105521` carried on: front G0-G4, G6, G7 and the new G10
finished, G8 three balls into its search, G9 not started; backward G4 still in CONFIRM. `AimConstants`'
`HOODED_STANDING_HOOD_DEG` comes from this session's front spots from 1.0 m out (G6, G7, G10).

`tools/shots/fit-shots.js` on this session's 154 standing hooded balls (`tools/analysis/tuning_to_fit.py`, no
calibration points) put the model at exit speed x1.01, launch offset 10.5 deg and a bounce-out limit of 0.60 (log
likelihood -156.7 against -249.2 for `inputs.json`). `inputs.json` and `ShotTable` were left as they are: a volley's
trims are tuned on the table, so a new table moves every tuned volley spot.
