#!/usr/bin/env bash
# Runs ON THE ROBOT: stop the detached Nav2 launch (its whole process group).
here="$(cd "$(dirname "$0")/.." && pwd)"
pg=$(cat "$here/logs/nav2.pid" 2>/dev/null) || { echo "Nav2 not running (no pid file)"; exit 0; }
# Detached jobs ignore SIGINT, so this usually falls through to SIGTERM, which ros2 launch handles.
kill -INT -- -"$pg" 2>/dev/null
for i in $(seq 15); do kill -0 -- -"$pg" 2>/dev/null || break; sleep 1; done
kill -0 -- -"$pg" 2>/dev/null && kill -TERM -- -"$pg"
for i in $(seq 10); do kill -0 -- -"$pg" 2>/dev/null || break; sleep 1; done
rm -f "$here/logs/nav2.pid"
echo "Nav2 stopped."
