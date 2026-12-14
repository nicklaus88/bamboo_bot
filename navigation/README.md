# Navigation

Nav2 for Husky a200-0305, plus the field bringup wrapper and the Lichtblick GUI bridge.

Runs on: **robot** (`~/bamboo_bot/navigation`).

| Path | What |
|---|---|
| `scripts/bringup.bash` | Field bringup: GUI bridge → localization (`localization/scripts/field_run.bash`) → GPS heading gate → Nav2. `--drive` sends to `cmd_vel` (asks for confirmation); otherwise `nav2_test_cmd_vel`, which drives nothing |
| `scripts/nav2_start.bash` / `scripts/nav2_stop.bash` | Start Nav2 detached and wait until it is active / stop its process group |
| `launch/husky_nav2.launch.py` | Nav2 servers, custom BTs, latched `nav2/mode` |
| `config/husky_nav2.yaml` | Nav2 parameters (costmaps, controller, planner, ...) |
| `config/behavior_trees/` | Default Nav2 trees without the BackUp recovery (rear is blind) |
| `config/foxglove_bridge.yaml` | GUI bridge on port 8766, started by bringup |

Runtime logs and pid files go to `logs/` in this module (gitignored).
From the laptop, the usual entry point is `start_drive.sh` in the repo root.
