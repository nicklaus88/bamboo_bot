# Laptop GUI (Lichtblick) for ad-hoc navigation goals

Runs on: **laptop**. Files: `config/lichtblick_layout.json` (layout), `extensions/gps_goal_panel/` (custom panel),
`tools/fetch_tiles.py` (offline imagery → `data/map_tiles/`). The robot-side half is
`localization/nodes/goal_relay.py` and the bridge config `navigation/config/foxglove_bridge.yaml`.

## Connect
1. Start the robot stack (`navigation/scripts/bringup.bash`, on the robot `~/bamboo_bot/navigation/scripts/bringup.bash`, or `start_drive.sh` from the laptop). It also starts the GUI bridge.
2. In Lichtblick: **Open connection → Foxglove WebSocket → `ws://192.168.1.2:8766`**.
   Port 8766 exists only while bringup is running; Clearpath's own bridge on 8765 is not used.
3. First time only: **Layouts → Import from file… → `gui/config/lichtblick_layout.json`**.

## Use
- **Status line** (`gui/status`): mode (TEST = no motion / DRIVE), heading set?, GPS quality,
  navigation progress, and the last event (e.g. why a goal was rejected).
- **Where things are**: the 3D panel follows the robot (north up). The goal is a column with a
  label: green = navigating, grey = reached/cancelled, red = failed, orange = test-mode run
  ended (in TEST mode the wheels never move, so every goal ends this way). On the Map panel the robot's
  GPS is blue and the goal red.
- **Click a goal**: in the 3D panel, use the publish-pose tool, click the spot and drag the
  direction (any display frame works; the relay converts to `map`). Goes to `goal_relay`, which checks heading, GPS fix and distance (≤ 45 m)
  before sending it to Nav2.
- **Lat/lon goal**: edit `latitude` / `longitude` in the "Go to lat/lon" box, press the button.
  0/0 or blank is rejected.
- **CANCEL GOAL** stops the current goal. A new goal replaces the running one.

## Needs on the robot
`localization/nodes/goal_relay.py` running (on the robot from `~/bamboo_bot/localization`, started with `-r __ns:=/a200_0305 -r /tf:=tf -r /tf_static:=tf_static`),
plus localization and Nav2 (bringup).

## Map imagery (offline)
Aerial imagery of the Frazier Rogers Hall area (public-domain USDA NAIP, 0.3 m, zoom 14–19,
600 m radius) is in `data/map_tiles/` (re-download: `python3 gui/tools/fetch_tiles.py`). Before opening
Lichtblick, serve it from the laptop, no internet needed:

    python3 -m http.server 8000 -d "/home/nick/Bamboo Bot/data/map_tiles"

Both the Map panel (custom layer) and the GPS Goal Map panel read `http://localhost:8000`.

## GPS Goal Map panel (click on the satellite map)
`gui/extensions/gps_goal_panel/gps-goal-map.foxe`: install once via Lichtblick menu → Extensions (or drag the
file onto the window), then Add panel → **GPS Goal Map**. Click the map to place a goal (orange),
press **Send goal** to publish it to `gui/goal_gps`; **Clear** discards it. Drag to pan, wheel
to zoom. Robot = blue (with GPS accuracy circle), current goal = red. Tiles come from
`http://localhost:8000/{z}/{x}/{y}.jpg` if served, otherwise online imagery.
