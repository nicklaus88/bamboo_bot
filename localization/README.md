# Localization

GPS + wheel/gyro localization for Husky a200-0305: `navsat_transform` plus a global EKF, with
true heading from GPS Doppler course (`gps_heading_init.py`), since the UM6 heading is unusable.
Map frame = ENU, origin at the first GPS fix.

Runs on: **robot** (`~/bamboo_bot/localization`). Analysis tools in `tools/` run on the **laptop**.

| Path | What |
|---|---|
| `scripts/field_run.bash` | Field run: zero gyros, start localization, record a bag. Usually started by `navigation/scripts/bringup.bash` |
| `launch/husky_localization.launch.py` | `gps_heading_init` + `navsat_transform` + `ekf_global` |
| `config/husky_localization.yaml` | Parameters for the nodes above |
| `config/waypoints/` | Waypoint files for `gps_waypoints.py send` (`test_wps.yaml`: 2 test points from the robot) |
| `config/local_ekf_from_robot.yaml` | Copy of the robot's local EKF config, used by replays |
| `nodes/gps_heading_init.py` | Odom→ENU heading offset from GPS Doppler course; pins the map datum |
| `nodes/gps_waypoints.py` | `record` / `synth` / `send` GPS waypoints to Nav2 |
| `nodes/goal_relay.py` | Lichtblick GUI goals → Nav2 `NavigateToPose`, with safety checks (see `gui/README.md`) |
| `tools/replay_localization.bash` | Replay a bag through the stack on the laptop → `data/replay/<run>_outputs.npz` |
| `tools/capture_outputs.py` | Used by the replay script to save outputs |
| `tools/heading_check.py` | Score a replay's heading/position against GPS |
| `tools/gate_count.py`, `tools/drive_review.py`, `tools/lidar_odom_trial.py` | One-off bag analyses (usage in each docstring) |

Runtime logs go to `logs/` in this module (gitignored).

## Replay on the laptop (from the repo root)
```bash
bash localization/tools/replay_localization.bash data/bags/<run> [rate]
python3 localization/tools/heading_check.py data/replay/<run>_outputs.npz
```
