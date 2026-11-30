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
