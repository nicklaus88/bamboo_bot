# Data

Field data. Everything here is gitignored except the `.log` files in `replay/` and `field_logs/`.

| Path | What |
|---|---|
| `bags/` | MCAP recordings (`ros2 bag`), one folder per run |
| `replay/` | Laptop replay outputs: `<run>_outputs.npz` (ignored) and `<run>.*.log` (tracked) |
| `field_logs/` | Localization and goal_relay logs copied from the robot after field runs |
| `map_tiles/` | Offline aerial imagery for Lichtblick (`gui/tools/fetch_tiles.py`) |
| `media/photos/` | Photos; the `drive-download-*.zip` has bamboo-site photos (2026-12-02) |
| `media/demo/` | Demo videos (drive_02) |

## Runs in `bags/`
| Run | Notes |
|---|---|
| `test1_20261020_225916_736255` | Early test recording |
| `test_20261106_152335_919542` | Test recording |
| `lidar_eval_01` | Indoor, cluttered; lidar scan-vs-cloud evaluation |
| `lidar_open_01` | Outdoor, open, static |
| `gps_loop_01_*` | GPS loop, Frazier Rogers Hall parking lot |
| `gps_nav_01_*` … `gps_nav_03_*` | GPS navigation runs, parking lot |
| `drive_01_*` | First real Nav2 drive; poor GPS (fix sd ~7 m), heading init failed |
| `drive_02_*` | Nav2 drive (demo videos in `media/demo/`) |

All GPS runs so far are from the parking lot, not the bamboo site.
