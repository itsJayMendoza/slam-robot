# Session survey_003: robot survey, 0.25 m spacing (IDW and Kriging)

| IDW | Ordinary Kriging |
|---|---|
| ![IDW heatmap](processed/heatmap_IDW_Yumi_2.4G.png) | ![Kriging heatmap](processed/heatmap_Kriging_Yumi_2.4G.png) |

Left panel of each picture: Yumi 2.4G. Right panel: all networks (the strongest at each cell).
Black dots are the measured spots (number above, median dBm below); hatched cells are more than
0.8 m from any measured spot, so their values are extrapolated.

## Setup

| Item | Value |
|---|---|
| Robot | Autonomous stop-and-scan survey (Nav2 + AMCL on the saved map), Raspberry Pi 4B + TP-Link Archer T3U Plus in passive monitor mode, channels 1-11 |
| Map | `room1_run2`, made with slam_toolbox, 5 cm cells (`map/`) |
| Points | 0.25 m grid, 59 planned; 30 scanned, 29 skipped by the operator (out of reach of the robot's power cable), none unreachable |
| Per point | Drive there, wait until still (1 s), scan for 5 s |
| Antenna | On the robot, about 15 cm above the floor (a mast at 0.7-1.2 m is planned) |
| Duration | 411 s from the first point to the last scan |
| Recording | One record per beacon heard (1,958), nothing filtered on the robot |

## Files

| Path | Contents |
|---|---|
| `raw/notification.json` | Session summary: status, start/end time, record count (1,958), SHA-256 of the records |
| `raw/records.json` | The 1,958 raw records, each with the robot's measured position and heading |
| `raw/waypoints.json` | The 30 surveyed points (intended positions) |
| `raw/survey_meta.json` | Survey settings, every point's status, number of tries, measured position and timing |
| `raw/plan/` | The point plan (`waypoints.json`, and `waypoints.csv` for marking points on the floor) |
| `map/` | The map used for navigation and for the grid |
| `processed/cleaning.json` | Counts per rejection reason and every rejected record with its reason |
| `processed/merged.json` | One median per network (BSSID) per point, with readings, std, min, max; measured positions |
| `processed/sets.json` | Per-network point sets (strongest BSSID per point) |
| `processed/grid.json` | Grid layout (31 x 40 cells of 0.25 m) and the free-floor mask |
| `processed/IDW_<network>.json`, `IDW_ALL.json` | IDW estimate (power 2) for every cell, per network and all-networks |
| `processed/Kriging_<network>.json`, `Kriging_ALL.json` | Ordinary Kriging estimate and variance for every cell, with the fitted variogram |
| `processed/summary.json` | What ran, what was skipped and why, the settings used and the map fingerprint |
| `processed/heatmap_*.png` | The two pictures above |

## Results

- **Transfer checks:** record count, SHA-256 and sequence numbers all match the notification.
- **Positioning:** the robot stopped on average 9 cm (at most 11.5 cm) from each planned point;
  the measured position is what the heatmaps use.
- **Cleaning:** 813 of 1,958 records kept. Rejected: 1,049 heard off-channel, 90 invalid (the
  adapter's fixed placeholder value), 6 outliers.
- **Networks:** 9 heard, all WPA2, on channels 1-11. IDW ran for the 7 heard at 3 or more points,
  Kriging for the 5 heard at 20 or more:

  | Network | Points | Median (dBm) | Range (dBm) | IDW | Kriging |
  |---|---|---|---|---|---|
  | Yumi 2.4G | 30 | -39.5 | -49.0 to -29.5 | yes | yes |
  | GiannaAizelle | 30 | -37.0 | -43.0 to -31.0 | yes | yes |
  | Akhies29 2.4G | 30 | -62.5 | -83.0 to -53.5 | yes | yes |
  | LUHAN 2.4G | 30 | -86.0 | -89.0 to -78.0 | yes | yes |
  | Jesuslovesyou 2.4G | 21 | -89.0 | -95.0 to -85.0 | yes | yes |
  | dezz_batangas | 5 | -92.0 | -95.5 to -89.0 | yes | no (5 of 20 points) |
  | PLDTHOMEFIBR2hReN | 3 | -108.0 | -112.0 to -90.0 | yes | no (3 of 20) |
  | Jaydon 2.4G | 1 | -94.0 | | no (1 of 3) | no |
  | PLDTHOMEFIBRe5C7U | 1 | -91.0 | | no (1 of 3) | no |

- **IDW vs Kriging:** on the floor cells, the two estimates differ by 0.3-0.7 dB on average for
  Yumi 2.4G, GiannaAizelle, LUHAN 2.4G and Jesuslovesyou 2.4G, and by 2.0 dB for Akhies29 2.4G.
  IDW passes through every measured value, so it shows small spots around single points; Kriging
  is smoother. For Yumi 2.4G the fitted variogram (spherical) has a range of about 1.8 m and a large
  nugget (7.6 dB²): neighbouring points 25 cm apart often differ by several dB, which Kriging treats
  as short-range variation and smooths out.
- **Stability within a point (Yumi 2.4G):** median of 7 readings per point; the spread is within
  3 dB at 93% of the points (median 1.0 dB).
- **All-networks view:** GiannaAizelle is the strongest at most points, Yumi 2.4G at the rest.

## Reproduce

From the repository root (see `docs/DEVELOPMENT.md` for the Docker setup):

    docker/run.sh "python3 -m slam_robot_postprocess.pipeline data/sessions/survey_003/raw \
        --store /tmp/store --map data/sessions/survey_003/map/room1_run2.yaml"
    PYTHONPATH=src/slam_robot_postprocess:src/slam_robot_waypoints python3 -m slam_robot_postprocess.preview \
        /tmp/store/sessions/survey_003/processed --map data/sessions/survey_003/map/room1_run2.yaml \
        --network "Yumi 2.4G" --method Kriging
