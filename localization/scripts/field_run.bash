#!/usr/bin/env bash
# Field run on the Husky: zero the gyros, start GPS localization, record everything.
#
#   bash ~/bamboo_bot/localization/scripts/field_run.bash [run_name] [--no-zero] [--points] [--manual-heading DEG]
#
# --manual-heading DEG: TEST ONLY, for a parked robot. Assume the robot faces DEG (ENU:
#   0 = east, 90 = north) instead of measuring it by driving.
#
# Keep the robot STILL until "Recording" is printed (gyro zeroing needs ~5 s of stillness).
# Stop with Ctrl+C, or when started detached: kill -TERM $(cat ~/bamboo_bot/localization/logs/field_run.pid). It stops the
# recorder first so the bag is finalised, then the localization stack.
# Recordings: ~/bamboo_bot/data/bags/<run_name>_<timestamp>/
# Localization log: ~/bamboo_bot/localization/logs/<run_name>_<timestamp>.log
source /etc/clearpath/setup.bash >/dev/null 2>&1  # before set -u: setup scripts use unset variables
set -euo pipefail
set -m  # job control: background jobs keep SIGINT (non-interactive bash would ignore it)

name=gps_nav; zero=1; points=0; heading=nan
while (( $# )); do
  case "$1" in
    --no-zero) zero=0 ;;
    --points) points=1 ;;
    --manual-heading) heading="$2"; shift ;;
    -*) echo "Unknown option $1" >&2; exit 2 ;;
    *) name="$1" ;;
  esac
  shift
done

here="$(cd "$(dirname "$0")/.." && pwd)"  # module root
recorder="$here/../recording/nodes/record_teleop.py"
ns=/a200_0305
stamp="$(date +%Y%m%d_%H%M%S)"
mkdir -p "$here/logs"
log="$here/logs/${name}_${stamp}.log"
echo $$ > "$here/logs/field_run.pid"
export ROS_SUPER_CLIENT=TRUE

# A detached start (nohup ... &) leaves SIGINT ignored, and children inherit that, so the
# recorder could never be stopped cleanly. Reset SIGINT to default before exec'ing children.
dfl=(python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])')

# Send SIGINT, wait up to $2 seconds, then SIGTERM.
stop_proc() {
  local pid=$1 grace=$2 target=$1
  [[ ${3:-} == group ]] && target="-$1"
  kill -INT -- "$target" 2>/dev/null || return 0
  for ((i = 0; i < grace; i++)); do kill -0 "$pid" 2>/dev/null || break; sleep 1; done
  kill -0 "$pid" 2>/dev/null && kill -TERM -- "$target" 2>/dev/null
  wait "$pid" 2>/dev/null || true
}

loc_pid=""; rec_pid=""
stop() {
  trap - INT TERM EXIT
  echo; echo "Stopping..."
  [[ -n $rec_pid ]] && stop_proc "$rec_pid" 20          # recorder first: bag finalised here
  [[ -n $loc_pid ]] && stop_proc "$loc_pid" 10 group    # then the whole localization launch
  rm -f "$here/logs/field_run.pid"
  echo "Done. Localization log: $log"
  grep -h -E "Heading initialised|MANUAL HEADING" "$log" | cut -c1-200 ||
    echo "(heading was never initialised: drive straight for a few seconds above 0.15 m/s)"
}
trap stop INT TERM EXIT

if (( zero )); then
  echo "Zeroing gyros: keep the robot still..."
  timeout 15 ros2 service call $ns/sensors/imu_0/imu/reset umx_driver/srv/Um6Reset "{zero_gyros: true}" >/dev/null
  sleep 5
fi

echo "Starting localization stack (log: $log)"
"${dfl[@]}" ros2 launch "$here/launch/husky_localization.launch.py" manual_heading_deg:="$heading" > "$log" 2>&1 &
loc_pid=$!
sleep 6

extra=(
  $ns/odometry/global $ns/odometry/gps $ns/gps/filtered $ns/gps_heading/imu
  $ns/platform/mcu/status/power
)
(( points )) && extra+=($ns/sensors/lidar3d_0/points)
args=(--name "$name")
for t in "${extra[@]}"; do args+=(--extra-topic "$t"); done

echo "Recording. Drive: >= 10 m straight first, then your route, return to start, stop 1 min."
"${dfl[@]}" python3 "$recorder" "${args[@]}" &
rec_pid=$!
wait "$rec_pid"
