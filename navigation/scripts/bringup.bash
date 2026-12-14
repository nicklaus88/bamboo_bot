#!/usr/bin/env bash
# Field bringup ON THE ROBOT: localization + recording, GPS heading gate, then Nav2.
#
#   bash ~/bamboo_bot/navigation/scripts/bringup.bash [run_name] [--drive] [--points] [--no-zero] [--manual-heading DEG]
#
#   --drive   Nav2 publishes to cmd_vel and DRIVES THE ROBOT (asks for confirmation).
#             Without it, Nav2 publishes to nav2_test_cmd_vel, which nothing listens to.
#   Other options go to localization/scripts/field_run.bash (owned by the localization setup).
#
# Order: 1. keep the robot still while the gyros zero  2. drive straight a few metres with the
# joystick (>0.15 m/s) until the GPS heading is set  3. Nav2 starts; send waypoints
# (gps_waypoints.py send ...). Ctrl+C stops Nav2 first, then localization and the recording.
# The laptop GUI (Lichtblick) connects to ws://<robot>:8766 from the start; see foxglove_bridge.yaml.
source /etc/clearpath/setup.bash >/dev/null 2>&1
export ROS_SUPER_CLIENT=TRUE
ns=/a200_0305
here="$(cd "$(dirname "$0")/.." && pwd)"
topic=nav2_test_cmd_vel; fr_args=()
for a in "$@"; do [[ $a == --drive ]] && topic=cmd_vel || fr_args+=("$a"); done

if [[ $topic == cmd_vel ]]; then
  echo "Nav2 will DRIVE the robot. Joystick overrides it; know where the e-stop is."
  read -r -p "Type 'drive' to continue: " ok
  [[ $ok == drive ]] || { echo "Cancelled."; exit 1; }
fi

# Refuse to start on top of an earlier run: two localization stacks would both publish map->odom.
for f in "$here/logs/nav2.pid" "$here/logs/bridge.pid" "$here/../localization/logs/field_run.pid"; do
  p=$(cat "$f" 2>/dev/null) && kill -0 "$p" 2>/dev/null &&
    { echo "ABORT: still running from an earlier start (pid $p in $f). Stop that first." >&2; exit 1; }
done

fr_pid=""; ns_pid=""
stop() {
  trap - INT TERM EXIT
  # nav2_start may still be starting Nav2: stop it first so it cannot launch after nav2_stop.
  [[ -n $ns_pid ]] && kill -TERM "$ns_pid" 2>/dev/null && wait "$ns_pid" 2>/dev/null
  echo; echo "Stopping Nav2..."; bash "$here/scripts/nav2_stop.bash"
  if [[ -n $fr_pid ]] && kill -0 "$fr_pid" 2>/dev/null; then
    echo "Stopping localization and recording..."
    kill -TERM "$fr_pid"; wait "$fr_pid" 2>/dev/null
  fi
  if bp=$(cat "$here/logs/bridge.pid" 2>/dev/null); then
    # foxglove_bridge can ignore SIGTERM after a client has connected (seen 2026-12-11): KILL after 10 s.
    echo "Stopping GUI bridge..."; kill -TERM -- -"$bp" 2>/dev/null
    for _ in $(seq 10); do kill -0 -- -"$bp" 2>/dev/null || break; sleep 1; done
    kill -KILL -- -"$bp" 2>/dev/null; rm -f "$here/logs/bridge.pid"
  fi
}
trap stop INT TERM EXIT

# GUI bridge first, so the laptop can watch the heading gate. Pid written from inside the new
# session (= its process group), as in nav2_start.bash.
mkdir -p "$here/logs"
setsid nohup bash -c 'echo $$ > "$0"; exec ros2 run foxglove_bridge foxglove_bridge --ros-args --params-file "$1"' \
  "$here/logs/bridge.pid" "$here/config/foxglove_bridge.yaml" > "$here/logs/bridge.log" 2>&1 < /dev/null &
sleep 2
if ! kill -0 "$(cat "$here/logs/bridge.pid" 2>/dev/null)" 2>/dev/null; then
  echo "WARNING: GUI bridge failed to start (see $here/logs/bridge.log); continuing without it."
  rm -f "$here/logs/bridge.pid"
fi

bash "$here/../localization/scripts/field_run.bash" "${fr_args[@]}" &
fr_pid=$!

echo "Waiting for the GPS heading: drive straight a few metres above 0.15 m/s with the joystick,"
echo "in the open. The heading is only accepted while GPS is +-3 m or better."
n=0
until timeout 5 ros2 topic echo --once $ns/gps_heading/imu --field header.stamp > /dev/null 2>&1; do
  kill -0 "$fr_pid" 2>/dev/null || { echo "field_run.bash exited; aborting." >&2; exit 1; }
  if (( ++n % 6 == 0 )); then  # about every 30 s
    var=$(timeout 5 ros2 topic echo --once $ns/sensors/gps_0/fix --field position_covariance 2>/dev/null |
          grep -m1 -oE '[0-9]+\.?[0-9]*(e[-+]?[0-9]+)?|nan')
    sd=$(awk -v v="${var:-nan}" 'BEGIN { if (v + 0 > 0) printf "+-%.1f m", sqrt(v); else print "unknown" }')
    echo "Heading not set yet (GPS $sd, needs +-3 m): drive straight in the open, away from buildings."
  fi
done
echo "Heading set."

# Run in the background and wait: bash runs the stop trap only between commands, and a
# foreground nav2_start can take minutes. 'wait' returns as soon as a signal arrives.
bash "$here/scripts/nav2_start.bash" "$topic" &
ns_pid=$!
wait "$ns_pid" || exit 1
ns_pid=""
echo "READY. Send waypoints, e.g. python3 ~/bamboo_bot/localization/nodes/gps_waypoints.py send <file.yaml>."
echo "Ctrl+C to stop everything."
wait "$fr_pid"
