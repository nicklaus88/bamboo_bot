# bamboo_bot

Autonomous Clearpath Husky A200 for navigating to and inspecting bamboo culms in a commercial *D. asper* planting (Frostproof, FL). Platform: ROS 2 Jazzy, Ubuntu 24.04 / DGX OS 7.

## Repository layout
| Folder | Contents |
|---|---|
| [`simulation/`](simulation/README.md) | Procedural bamboo grove generator (USD) and the Isaac Sim 6.2 environment the robot is tuned against |
| [`platform/`](platform/README.md) | Husky hardware: Clearpath `robot.yaml`, URDF, laptop↔robot networking |
| [`localization/`](localization/README.md) | GPS + EKF localization, GPS heading, waypoints, GUI goal relay; replay/analysis tools |
| [`navigation/`](navigation/README.md) | Nav2 config/launch, behavior trees, field bringup |
| [`recording/`](recording/README.md) | Bag recorder (`ros2 bag` wrapper) |
| [`teleop/`](teleop/README.md) | Laptop PS4 joystick teleop |
| [`gui/`](gui/README.md) | Lichtblick layout, GPS goal map panel, offline map tiles |
| [`data/`](data/README.md) | Bags, replay outputs, field logs, media (large files gitignored) |
| `start_drive.sh` | One-command field start from the laptop |

The sim and the robot share one repo so that the ROS 2 packages and parameters tuned in simulation are the same ones deployed on the robot.

## Module layout
Every robot/laptop module uses the same subfolders (only those it needs):
`scripts/` bash entry points · `launch/` ROS 2 launch files · `config/` YAML/JSON/BT XML ·
`nodes/` Python nodes and CLIs · `tests/` unit tests · `tools/` offline analysis ·
`docs/` notes · `logs/` runtime output (gitignored). Scripts and launch files find files relative to
their **module root**, so a module folder can be copied to the robot as a whole.

| Laptop folder | Robot folder | Runs on |
|---|---|---|
| `localization/` | `~/localization` | robot (tools: laptop) |
| `navigation/` | `~/nav2` | robot |
| `recording/` | `~/teleop-recorder` | robot or laptop |
| `teleop/`, `gui/`, `platform/scripts/` | — | laptop |
| `platform/config/robot.yaml` | `/etc/clearpath/robot.yaml` | robot |

## Field quick start (laptop, on the Netgear Wi-Fi)
```bash
bash start_drive.sh [run_name]      # tile server + goal_relay + Nav2 bringup in DRIVE mode
```
Manual pieces: `source platform/scripts/connect_husky.bash`, then see each module's README.

## Deployment status
As of 2026-12-13 the robot still runs the **old flat layout** (e.g. `~/nav2/bringup.bash`,
`~/localization/goal_relay.py`). The laptop copies of `navigation/scripts/*.bash` and
`localization/scripts/field_run.bash` already use the new layout, so redeploy whole modules
before running them on the robot:
```bash
ssh robot@192.168.1.2 'for d in nav2 localization teleop-recorder; do mv ~/$d ~/$d.flat.bak; done'
scp -r navigation   robot@192.168.1.2:nav2
scp -r localization robot@192.168.1.2:localization
scp -r recording    robot@192.168.1.2:teleop-recorder
```
Old robot logs and bags stay in the `.flat.bak` folders. Then update the robot paths in
`start_drive.sh` (the comment there names them).
