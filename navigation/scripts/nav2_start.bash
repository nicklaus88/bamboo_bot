#!/usr/bin/env bash
# Runs ON THE ROBOT: start Nav2 detached and wait until it is active.
#   bash ~/bamboo_bot/navigation/scripts/nav2_start.bash [cmd_vel_topic]    (default nav2_test_cmd_vel: drives nothing)
# Stop with navigation/scripts/nav2_stop.bash. Log: navigation/logs/nav2.log
source /etc/clearpath/setup.bash >/dev/null 2>&1
export ROS_SUPER_CLIENT=TRUE
ns=/a200_0305; topic=${1:-nav2_test_cmd_vel}
here="$(cd "$(dirname "$0")/.." && pwd)"; mkdir -p "$here/logs"

# Safety gate. Test topic: nothing may listen. Real topic: twist_mux must listen
# (joystick priority 10 overrides Nav2's priority 1; e-stop locks out everything).
subs=$(timeout 10 ros2 topic info -v $ns/$topic 2>/dev/null | grep -c "^Node name: twist_mux" || true)
count=$(timeout 10 ros2 topic info $ns/$topic 2>/dev/null | sed -n 's/^Subscription count: //p')
if [[ $topic == nav2_test_cmd_vel && ${count:-0} != 0 ]]; then
  echo "ABORT: $ns/$topic has $count subscriber(s); it must have none." >&2; exit 1
fi
if [[ $topic != nav2_test_cmd_vel && $subs == 0 ]]; then
  echo "ABORT: twist_mux is not subscribed to $ns/$topic." >&2; exit 1
fi

# The pid is written from inside the new session, so it is always the process-group id that
# nav2_stop.bash signals (setsid may fork, making $! the wrong process).
launch() {
  rm -f "$here/logs/nav2.pid"
  setsid nohup bash -c 'echo $$ > "$0"; exec ros2 launch "$1" cmd_vel_topic:="$2"' \
    "$here/logs/nav2.pid" "$here/launch/husky_nav2.launch.py" "$topic" \
    >> "$here/logs/nav2.log" 2>&1 < /dev/null &
}
active() { [[ $(timeout 5 ros2 lifecycle get $ns/bt_navigator 2>/dev/null) == "active [3]" ]]; }
# Normally active in ~5 s. On 2026-12-11 one start stalled for minutes: a server's reply to the
# lifecycle manager was lost ("failed to send response ... timeout", DDS discovery), so retry once.
trap 'bash "$here/scripts/nav2_stop.bash" > /dev/null; exit 1' TERM
: > "$here/logs/nav2.log"
for attempt in 1 2; do
  launch
  end=$((SECONDS + 45))
  until active || (( SECONDS > end )); do sleep 1; done
  active && break
  echo "Nav2 not active after 45 s (attempt $attempt); restarting it. See $here/logs/nav2.log" >&2
  bash "$here/scripts/nav2_stop.bash" > /dev/null
done
active || { echo "ABORT: Nav2 did not become active; see $here/logs/nav2.log" >&2; exit 1; }
trap - TERM
# Anything marked before the GPS heading was set is rotated wrong: start the global map fresh.
timeout 15 ros2 service call $ns/global_costmap/clear_entirely_global_costmap \
  nav2_msgs/srv/ClearEntireCostmap "{}" > /dev/null
echo "Nav2 active (velocity -> $ns/$topic), global costmap cleared."
