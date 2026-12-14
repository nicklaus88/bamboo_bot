// GPS Goal Map: a Lichtblick panel. Satellite map with the robot (blue) and the current goal
// (red, from goal_relay). Click to place a pending goal (orange), press "Send goal" to publish it
// as sensor_msgs/NavSatFix on gui/goal_gps; goal_relay checks it and sends it to Nav2.
// Plain JS (no build step). Drag to pan, wheel to zoom.
"use strict";

const NS = "/a200_0305";
const T_FIX = NS + "/sensors/gps_0/fix";
const T_GOAL = NS + "/gui/goal_fix";
const T_STATUS = NS + "/gui/status";
const T_SEND = NS + "/gui/goal_gps";
const LOCAL_TILES = "http://localhost:8000/{z}/{x}/{y}.jpg"; // offline tiles, if served
const ONLINE_TILES = "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}";
const MAX_TILE_Z = 19; // deeper zooms enlarge z19 tiles
const MIN_Z = 14, MAX_Z = 22;
const START = { lat: 29.6441, lon: -82.3457 }; // Frazier Rogers Hall, until the first fix

// --- Web Mercator (pixels at zoom z) ---
const worldSize = (z) => 256 * Math.pow(2, z);
function project(lat, lon, z) {
  const s = Math.sin((lat * Math.PI) / 180);
  return {
    x: ((lon + 180) / 360) * worldSize(z),
    y: (0.5 - Math.log((1 + s) / (1 - s)) / (4 * Math.PI)) * worldSize(z),
  };
}
function unproject(x, y, z) {
  const n = Math.PI * (1 - (2 * y) / worldSize(z));
  return { lat: (Math.atan(Math.sinh(n)) * 180) / Math.PI, lon: (x / worldSize(z)) * 360 - 180 };
}
function metres(a, b) {
  const k = Math.PI / 180, dLat = (b.lat - a.lat) * k, dLon = (b.lon - a.lon) * k;
  const h = Math.sin(dLat / 2) ** 2 + Math.cos(a.lat * k) * Math.cos(b.lat * k) * Math.sin(dLon / 2) ** 2;
  return 2 * 6371000 * Math.asin(Math.sqrt(h));
}

function initPanel(context) {
  const root = context.panelElement;
  root.style.cssText = "display:flex;flex-direction:column;height:100%;font:13px sans-serif;background:#222;color:#eee";
  root.innerHTML = `
    <div data-r="status" style="padding:4px 6px;background:#333;white-space:normal">waiting for gui/status (goal_relay running?)</div>
    <canvas data-r="map" style="flex:1;min-height:0;cursor:crosshair;width:100%"></canvas>
    <div style="display:flex;gap:6px;align-items:center;padding:4px 6px;background:#333;flex-wrap:wrap">
      <span data-r="pending" style="flex:1;min-width:180px">Click the map to place a goal</span>
      <button data-r="send" disabled style="background:#1e88e5;color:#fff;border:0;padding:6px 12px;font-weight:bold">Send goal</button>
      <button data-r="clear" style="padding:6px 10px">Clear</button>
      <button data-r="center" style="padding:6px 10px">Center on robot</button>
    </div>`;
  const $ = (r) => root.querySelector(`[data-r="${r}"]`);
  const canvas = $("map"), ctx2d = canvas.getContext("2d");

  let center = { ...START }, zoom = 19, centred = false;
  let robot = null, goal = null, pending = null;
  const tiles = new Map(); // key -> {img, ok}

  function tile(z, x, y) {
    const key = `${z}/${x}/${y}`;
    let t = tiles.get(key);
    if (!t) {
      const img = new Image();
      t = { img, ok: false };
      img.onload = () => { t.ok = true; draw(); };
      img.onerror = () => { // local server missing this tile: fall back to online imagery once
        if (img.src.startsWith("http://localhost")) img.src = fill(ONLINE_TILES, z, x, y);
      };
      img.src = fill(LOCAL_TILES, z, x, y);
      tiles.set(key, t);
    }
    return t;
  }
  const fill = (u, z, x, y) => u.replace("{z}", z).replace("{x}", x).replace("{y}", y);

  function toScreen(p) {
    const c = project(center.lat, center.lon, zoom), q = project(p.lat, p.lon, zoom);
    return { x: canvas.width / 2 + q.x - c.x, y: canvas.height / 2 + q.y - c.y };
  }
  function toLatLon(sx, sy) {
    const c = project(center.lat, center.lon, zoom);
    return unproject(c.x + sx - canvas.width / 2, c.y + sy - canvas.height / 2, zoom);
  }
  const mPerPx = () => (156543.03 * Math.cos((center.lat * Math.PI) / 180)) / Math.pow(2, zoom);

  function dot(p, colour, r, label) {
    const s = toScreen(p);
    ctx2d.beginPath(); ctx2d.arc(s.x, s.y, r, 0, 2 * Math.PI);
    ctx2d.fillStyle = colour; ctx2d.fill(); ctx2d.lineWidth = 2; ctx2d.strokeStyle = "#fff"; ctx2d.stroke();
    if (label) {
      ctx2d.font = "bold 13px sans-serif"; ctx2d.lineWidth = 3; ctx2d.strokeStyle = "#000";
      ctx2d.strokeText(label, s.x + r + 4, s.y + 4); ctx2d.fillStyle = "#fff"; ctx2d.fillText(label, s.x + r + 4, s.y + 4);
    }
    return s;
  }

  function draw() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
    ctx2d.fillStyle = "#555"; ctx2d.fillRect(0, 0, w, h);
    const tz = Math.min(zoom, MAX_TILE_Z), scale = Math.pow(2, zoom - tz), size = 256 * scale;
    const c = project(center.lat, center.lon, zoom), ox = c.x - w / 2, oy = c.y - h / 2;
    const n = Math.pow(2, tz);
    for (let ty = Math.floor(oy / size); ty <= Math.floor((oy + h) / size); ty++) {
      for (let tx = Math.floor(ox / size); tx <= Math.floor((ox + w) / size); tx++) {
        if (ty < 0 || ty >= n) continue;
        const t = tile(tz, ((tx % n) + n) % n, ty);
        if (t.ok) ctx2d.drawImage(t.img, tx * size - ox, ty * size - oy, size, size);
      }
    }
    if (robot) {
      const s = toScreen(robot), r = robot.sd / mPerPx();
      if (r > 8) { ctx2d.beginPath(); ctx2d.arc(s.x, s.y, r, 0, 2 * Math.PI); ctx2d.fillStyle = "rgba(33,150,243,0.15)"; ctx2d.fill(); }
    }
    if (goal) dot(goal, "#f44336", 8, "goal");
    if (pending) {
      if (robot) {
        const a = toScreen(robot), b = toScreen(pending);
        ctx2d.setLineDash([6, 4]); ctx2d.strokeStyle = "#ff9800"; ctx2d.lineWidth = 2;
        ctx2d.beginPath(); ctx2d.moveTo(a.x, a.y); ctx2d.lineTo(b.x, b.y); ctx2d.stroke(); ctx2d.setLineDash([]);
      }
      dot(pending, "#ff9800", 8, "new goal (not sent)");
    }
    if (robot) dot(robot, "#2196f3", 7, "robot");
    // scale bar
    const bar = [5, 10, 20, 50, 100, 200, 500].find((m) => m / mPerPx() > 60) || 500, px = bar / mPerPx();
    ctx2d.fillStyle = "rgba(0,0,0,0.6)"; ctx2d.fillRect(8, h - 26, px + 50, 20);
    ctx2d.fillStyle = "#fff"; ctx2d.fillRect(12, h - 14, px, 3); ctx2d.font = "12px sans-serif";
    ctx2d.fillText(`${bar} m`, px + 16, h - 11);
  }

  function updatePending() {
    if (!pending) { $("pending").textContent = "Click the map to place a goal"; $("send").disabled = true; return; }
    const d = robot ? `, ${metres(robot, pending).toFixed(1)} m from robot` : ", robot position unknown";
    $("pending").textContent = `New goal ${pending.lat.toFixed(6)}, ${pending.lon.toFixed(6)}${d}`;
    $("send").disabled = false;
  }

  // --- mouse: drag pans, a still click places the pending goal, wheel zooms ---
  let drag = null;
  canvas.addEventListener("mousedown", (e) => { drag = { x: e.offsetX, y: e.offsetY, moved: false }; });
  canvas.addEventListener("mousemove", (e) => {
    if (!drag) return;
    const dx = e.offsetX - drag.x, dy = e.offsetY - drag.y;
    if (!drag.moved && Math.hypot(dx, dy) < 5) return;
    drag.moved = true;
    center = toLatLon(canvas.width / 2 - dx, canvas.height / 2 - dy);
    drag.x = e.offsetX; drag.y = e.offsetY; draw();
  });
  canvas.addEventListener("mouseup", (e) => {
    if (drag && !drag.moved) { pending = toLatLon(e.offsetX, e.offsetY); updatePending(); draw(); }
    drag = null;
  });
  canvas.addEventListener("mouseleave", () => { drag = null; });
  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const at = toLatLon(e.offsetX, e.offsetY);
    zoom = Math.max(MIN_Z, Math.min(MAX_Z, zoom + (e.deltaY < 0 ? 1 : -1)));
    // keep the point under the cursor fixed
    const p = project(at.lat, at.lon, zoom);
    center = unproject(p.x - e.offsetX + canvas.width / 2, p.y - e.offsetY + canvas.height / 2, zoom);
    draw();
  }, { passive: false });

  // --- buttons ---
  context.advertise?.(T_SEND, "sensor_msgs/msg/NavSatFix");
  $("send").onclick = () => {
    if (!pending || !context.publish) return;
    context.publish(T_SEND, {
      header: { stamp: { sec: 0, nanosec: 0 }, frame_id: "gps_goal_map" },
      status: { status: 0, service: 1 },
      latitude: pending.lat, longitude: pending.lon, altitude: 0,
      position_covariance: [0, 0, 0, 0, 0, 0, 0, 0, 0], position_covariance_type: 0,
    });
    pending = null; updatePending(); draw();
  };
  $("clear").onclick = () => { pending = null; updatePending(); draw(); };
  $("center").onclick = () => { if (robot) { center = { lat: robot.lat, lon: robot.lon }; draw(); } };

  // --- data ---
  context.subscribe([{ topic: T_FIX }, { topic: T_GOAL }, { topic: T_STATUS }]);
  context.watch("currentFrame");
  context.onRender = (state, done) => {
    for (const ev of state.currentFrame || []) {
      const m = ev.message;
      if (ev.topic === T_FIX && Number.isFinite(m.latitude) && m.status.status >= 0) {
        robot = { lat: m.latitude, lon: m.longitude, sd: Math.sqrt(Math.max(0, m.position_covariance[0])) };
        if (!centred) { center = { lat: robot.lat, lon: robot.lon }; centred = true; }
      } else if (ev.topic === T_GOAL && Number.isFinite(m.latitude)) {
        goal = { lat: m.latitude, lon: m.longitude };
      } else if (ev.topic === T_STATUS) {
        $("status").textContent = m.data;
      }
    }
    updatePending(); draw(); done();
  };

  const ro = new ResizeObserver(draw);
  ro.observe(canvas);
  draw();
  return () => ro.disconnect();
}

module.exports.activate = function activate(extensionContext) {
  extensionContext.registerPanel({ name: "GPS Goal Map", initPanel });
};
