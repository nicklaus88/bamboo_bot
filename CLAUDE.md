# Agent guide: bamboo_bot

Start with `README.md` (module map, laptop↔robot folders, deployment status), then the README of
the module you are working in. Each module README has a file table.

## Layout rules
- One folder per subsystem; inside it, the same subfolders: `scripts/ launch/ config/ nodes/
  tests/ tools/ docs/` (only those needed). Runtime `logs/` sits at the module root and is gitignored.
- Code finds files relative to the **module root** (`$(dirname "$0")/..` in bash,
  `Path(__file__).resolve().parents[1]` in Python); other modules via `$here/../<module>`.
  Never hard-code `/home/nick/...` or `~/...` paths in code (comments/usage text may show `~/bamboo_bot/...`).
- Large data goes in `data/` (see `data/README.md`), never in a module.
- `simulation/` is excluded from this laptop's checkout (git sparse-checkout); don't touch it here.

## Robot facts
- Husky A200 `a200-0305`, ROS 2 Jazzy, namespace `/a200_0305`, TF remapped `-r /tf:=tf -r /tf_static:=tf_static`.
- `robot@192.168.1.2`, Fast DDS discovery server on `:11811` (`platform/scripts/connect_husky.bash`).
- The robot has a sparse git checkout at `~/bamboo_bot` (robot-only files: `platform/scripts/robot_sparse_checkout.txt`),
  deployed with `git push robot main`. The robot has no internet; never assume it can fetch.
- The robot's clock is unreliable (dead CMOS battery): find runs by name, not date.
- Laptop replays run isolated: private `ROS_DOMAIN_ID` (78 in `localization/tools/replay_localization.bash`), localhost only.
- Safety: Nav2 publishes to `nav2_test_cmd_vel` (drives nothing) unless bringup gets `--drive`. Don't change that default.

## Checks
```bash
/usr/bin/python3 -m unittest discover -v -s recording/tests
/usr/bin/python3 -m unittest discover -v -s teleop/tests
ros2 launch localization/launch/husky_localization.launch.py --show-args
ros2 launch navigation/launch/husky_nav2.launch.py --show-args
```
