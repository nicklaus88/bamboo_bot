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
their **module root**; modules reach each other with relative paths (`$here/../<module>`).

| Laptop folder | Robot folder | Runs on |
|---|---|---|
| `localization/` | `~/bamboo_bot/localization` | robot (tools: laptop) |
| `navigation/` | `~/bamboo_bot/navigation` | robot |
| `recording/` | `~/bamboo_bot/recording` | robot or laptop |
| `teleop/`, `gui/`, `platform/scripts/` | — | laptop |
| `platform/config/robot.yaml` | `/etc/clearpath/robot.yaml` | robot |

## Field quick start (laptop, on the Netgear Wi-Fi)
```bash
bash start_drive.sh [run_name]      # tile server + goal_relay + Nav2 bringup in DRIVE mode
```
Manual pieces: `source platform/scripts/connect_husky.bash`, then see each module's README.

## Deploying to the robot
The robot (no Wi-Fi; reach it over the cable or the Netgear router, no internet needed) has a
git checkout of this repo at `~/bamboo_bot`. It holds only what the robot runs: the sparse-checkout
patterns are in `platform/scripts/robot_sparse_checkout.txt` (no simulation, gui, teleop,
analysis tools, tests or docs). Commit on the laptop, then:
```bash
git push robot main        # the robot's working tree updates on push
```
Recordings on the robot go to `~/bamboo_bot/data/bags/` (same as `data/bags/` here); copy runs back with
`rsync -a robot@192.168.1.2:bamboo_bot/data/bags/<run> data/bags/`.

One-time setup (already done 2026-12-14), for reference:
```bash
ssh robot@192.168.1.2 'git init -b main ~/bamboo_bot && cd ~/bamboo_bot &&
  git config receive.denyCurrentBranch updateInstead &&
  git sparse-checkout set --no-cone --stdin' < platform/scripts/robot_sparse_checkout.txt
git remote add robot robot@192.168.1.2:bamboo_bot
git push robot main
```
