#!/usr/bin/env bash
# One-command field start from the laptop (on the Netgear Wi-Fi):
#   bash "/home/nick/Bamboo Bot/start_drive.sh" [run_name]
# Starts the offline map tile server if needed, checks goal_relay on the robot (starts it if missing),
# then runs Nav2 bringup in DRIVE mode in this terminal. Closing this terminal stops the robot.
run="${1:-drive_$(date +%H%M)}"
here="$(cd "$(dirname "$0")" && pwd)"
if ! ss -ltn | grep -q ':8000 '; then
  setsid nohup python3 -m http.server 8000 -d "$here/data/map_tiles" >/dev/null 2>&1 < /dev/null &
  echo "Map tile server started on port 8000."
else
  echo "Map tile server already running."
fi
ping -c1 -W3 192.168.1.2 >/dev/null || { echo "Robot not reachable at 192.168.1.2: are you on the Netgear Wi-Fi?"; exit 1; }
# Robot-side paths below target the robot's CURRENT flat layout (~/nav2, ~/localization).
# After redeploying the new module layout use ~/nav2/scripts/bringup.bash and ~/localization/nodes/goal_relay.py.
ssh robot@192.168.1.2 'pgrep -f "^python3 goal_relay.py" >/dev/null && echo "goal_relay running." || {
  cd ~/localization; setsid nohup bash -c "source /etc/clearpath/setup.bash >/dev/null 2>&1; export ROS_SUPER_CLIENT=TRUE; exec python3 goal_relay.py --ros-args -r __ns:=/a200_0305 -r /tf:=tf -r /tf_static:=tf_static" > logs/goal_relay.log 2>&1 < /dev/null &
  sleep 3; echo "goal_relay started."; }'
echo "Starting bringup '$run' in DRIVE mode. Keep the robot still for the gyro zero; type 'drive' when asked."
exec ssh -t robot@192.168.1.2 "bash ~/nav2/bringup.bash $run --drive"
