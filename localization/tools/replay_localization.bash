#!/usr/bin/env bash
# Replay a recording through the localization stack on this computer, isolated from the robot.
#   bash localization/tools/replay_localization.bash data/bags/<run_folder> [rate]
# Plays only raw inputs (wheel odom, IMU, GPS fix + velocity, static TF); runs the local EKF (robot's config)
# plus husky_localization.launch.py; saves outputs to data/replay/<run>_outputs.npz.
source /opt/ros/jazzy/setup.bash  # before set -u: setup.bash uses unset variables
set -euo pipefail
here="$(cd "$(dirname "$0")" && pwd)"; mod="$here/.."; out="$(cd "$here/../.." && pwd)/data/replay"; mkdir -p "$out"
bag="$(cd "$1" && pwd)"; rate="${2:-2.0}"
run="$(basename "$bag")"
# Isolation: private domain (78; the Nav2 session uses 77), localhost only, no discovery server.
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_DISCOVERY_SERVER ROS_SUPER_CLIENT ROS_STATIC_PEERS ROS_LOCALHOST_ONLY
ns=/a200_0305
pids=()
# Each component runs in its own process group (setsid), and cleanup signals whole groups:
# signalling only the ros2 run/launch wrapper left its child nodes running on the domain.
cleanup() {
  for p in "${pids[@]}"; do kill -TERM -- "-$p" 2>/dev/null || true; done
  sleep 2
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null || true; done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

setsid ros2 run robot_localization ekf_node --ros-args -r __node:=ekf_node -r __ns:=$ns \
  --params-file "$mod/config/local_ekf_from_robot.yaml" -p use_sim_time:=true \
  -r /tf:=tf -r /tf_static:=tf_static -r odometry/filtered:=platform/odom/filtered \
  > "$out/$run.local_ekf.log" 2>&1 & pids+=($!)
setsid ros2 launch "$mod/launch/husky_localization.launch.py" use_sim_time:=true > "$out/$run.localization.log" 2>&1 & pids+=($!)
setsid python3 "$here/capture_outputs.py" "$out/${run}_outputs.npz" > "$out/$run.capture.log" 2>&1 & pids+=($!)
sleep 4
SECONDS=0; ros2 bag play "$bag" --clock 50 --rate "$rate" --topics \
  $ns/platform/odom $ns/sensors/imu_0/data $ns/sensors/gps_0/fix $ns/sensors/gps_0/vel $ns/tf_static
echo "playback took ${SECONDS}s"; sleep 3
echo "Outputs: $out/${run}_outputs.npz"
grep -h "Heading initialised\|ERROR\|WARN" "$out/$run.localization.log" | head -10 || true
