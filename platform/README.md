# Platform

Husky A200 a200-0305 hardware, Clearpath configuration and laptop↔robot networking.

| Path | What |
|---|---|
| `config/robot.yaml` | Clearpath `robot.yaml`; deploy to `/etc/clearpath/robot.yaml` on the robot |
| `config/husky.urdf.xacro` | Robot description |
| `scripts/connect_husky.bash` | `source` on the laptop: ROS 2 env + discovery server, then checks for live odometry |
| `scripts/husky_terminal_commands.txt` | The same env settings as plain commands |
| `docs/HUSKY_ROS2_WIFI_SETUP.md` | Network / discovery server setup and troubleshooting |
| `docs/IMU_AND_TF_NOTES_2026-11-17.md` | IMU mounting and TF notes |
| `docs/husky_info_geometry.txt`, `docs/frames_2026-10-21_00.48.49.pdf` | Topic list and geometry dump, TF tree snapshot |
