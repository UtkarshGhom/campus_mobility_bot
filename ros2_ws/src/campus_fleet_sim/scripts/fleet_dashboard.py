#!/usr/bin/env python3
import io
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import rclpy
from PIL import Image
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String


MAP_PGM = "/home/utkarsh/ait_ws/AIT_Gazebo_SDF/maps/campus_clean.pgm"

HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>Smart Campus EV Fleet &amp; Digital Twin — Team ?</title>
<style>
  :root { --bg: #0b111b; --card: #131c2b; --border: #23324a; --text: #e6edf7; --muted: #8fa3bf; }
  * { box-sizing: border-box; font-family: 'Inter', system-ui, -apple-system, sans-serif; }
  body { margin: 0; background: var(--bg); color: var(--text); padding: 12px; }
  header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 10px; padding: 10px 16px; background: var(--card); border: 1px solid var(--border); border-radius: 10px; }
  h1 { font-size: 17px; margin: 0; }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 600; background: #16324f; color: #58b4ff; }
  .grid { display: grid; grid-template-columns: 1.08fr 1fr; gap: 12px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 11px; margin-bottom: 10px; }
  .card h2 { font-size: 12px; margin: 0 0 8px 0; color: #9ec5fe; text-transform: uppercase; letter-spacing: 0.05em; display: flex; justify-content: space-between; align-items: center; }
  canvas { width: 100%; border-radius: 8px; border: 1px solid var(--border); display: block; }
  #mapCanvas { background: #fff; }
  #lidarCanvas { background: #070d16; }
  .dispatch-row { display: grid; grid-template-columns: 115px 1fr auto auto auto; gap: 6px; align-items: center; margin-bottom: 7px; font-size: 12px; }
  select { background: #0f1724; color: var(--text); border: 1px solid var(--border); border-radius: 6px; padding: 6px 8px; font-size: 12px; }
  button { background: #2563eb; color: white; border: none; padding: 6px 10px; border-radius: 6px; cursor: pointer; font-size: 11px; font-weight: 600; }
  button.sec { background: #334155; }
  button.warn { background: #b45309; }
  button.danger { background: #b91c1c; }
  button.active-tab { background: #0284c7; outline: 2px solid #7dd3fc; }
  button:hover { opacity: 0.92; }
  .bots { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  .bot-card { background: #0f1724; border: 1px solid var(--border); border-radius: 8px; padding: 9px; }
  .bot-title { display: flex; justify-content: space-between; align-items: center; font-weight: 700; font-size: 12px; margin-bottom: 5px; }
  .bar-bg { width: 100%; height: 8px; background: #1f2b3d; border-radius: 99px; overflow: hidden; margin: 5px 0; }
  .bar-fill { height: 100%; transition: width 0.3s; }
  .metrics { font-size: 11px; color: var(--muted); line-height: 1.5; }
  .metrics b { color: var(--text); }
  .docks { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
  .dock-card { background: #0f1724; border: 1px solid var(--border); border-radius: 8px; padding: 8px; font-size: 11px; }
  .status-pill { display: inline-block; padding: 2px 7px; border-radius: 999px; font-size: 10px; font-weight: 700; }
  .FREE { background: #123b26; color: #4ade80; }
  .RESERVED { background: #3f2e10; color: #fbbf24; }
  .CHARGING { background: #12304a; color: #38bdf8; }
  .OCCUPIED { background: #1e293b; color: #cbd5e1; }
  .ALERT { background: #4c141c; color: #f87171; }
  .sensors-grid { display: grid; grid-template-columns: 1.25fr 1fr; gap: 10px; align-items: center; }
  .cam-img { width: 100%; border-radius: 8px; border: 1px solid var(--border); background: #070d16; min-height: 165px; object-fit: contain; }
  .aruco-row { display: flex; gap: 6px; flex-wrap: wrap; margin-top: 6px; margin-bottom: 6px; }
  .aruco-pill { padding: 3px 8px; border-radius: 6px; font-size: 11px; border: 1px solid var(--border); background: #0f1724; color: var(--muted); }
  .aruco-pill.ok { border-color: #22c55e; color: #4ade80; background: #0e2e1c; }
  .log { max-height: 105px; overflow-y: auto; font-size: 11px; font-family: monospace; background: #090e17; padding: 7px; border-radius: 6px; border: 1px solid var(--border); }
</style>
</head>
<body>
<header>
  <h1>⚡ Smart Campus EV Fleet &amp; Autonomous Charging Digital Twin</h1>
  <span class="badge">Team ? · Pre-Built Campus Map + Structured Routing</span>
</header>

<div class="grid">
  <div>
    <div class="card">
      <h2>
        <span>Pre-Built Campus Map · Roads, Buildings &amp; Live LiDAR Overlay</span>
        <span style="font-size:11px;color:#8fa3bf;text-transform:none;">Cyan dashed = Planned route · Green dots = Live LiDAR</span>
      </h2>
      <canvas id="mapCanvas" width="760" height="680"></canvas>
    </div>

    <div class="card">
      <h2>
        <span>Live Bot Sensor Inspector (Camera + YOLOv8/ArUco + 360° LiDAR)</span>
        <span style="display:flex;gap:5px;">
          <button id="tab_bot_1" class="active-tab" onclick="selectBot('bot_1')">Bot 1</button>
          <button id="tab_bot_2" class="sec" onclick="selectBot('bot_2')">Bot 2</button>
          <button id="tab_bot_3" class="sec" onclick="selectBot('bot_3')">Bot 3</button>
        </span>
      </h2>
      <div class="sensors-grid">
        <div>
          <img id="camFeed" class="cam-img" src="/api/camera?bot=bot_1" alt="Live Bot Camera"/>
        </div>
        <div>
          <canvas id="lidarCanvas" width="240" height="200"></canvas>
          <div id="lidarStats" class="metrics" style="margin-top:4px;text-align:center;">LiDAR waiting...</div>
        </div>
      </div>
      <div class="aruco-row" id="arucoRow"></div>
    </div>
  </div>

  <div>
    <div class="card">
      <h2>Mission Control · Assign Destination Per EV Bot</h2>
      <div id="dispatchPanel">
        <div class="dispatch-row">
          <b style="color:#60a5fa;">EV-Bot 1 (Blue)</b>
          <select id="dest_bot_1"></select>
          <button onclick="startMission('bot_1')">Start</button>
          <button class="sec" onclick="sendCmd({cmd:'return_to_dock', bot:'bot_1'})">Dock</button>
          <button class="danger" onclick="sendCmd({cmd:'stop_bot', bot:'bot_1'})">Stop</button>
        </div>
        <div class="dispatch-row">
          <b style="color:#4ade80;">EV-Bot 2 (Green)</b>
          <select id="dest_bot_2"></select>
          <button onclick="startMission('bot_2')">Start</button>
          <button class="sec" onclick="sendCmd({cmd:'return_to_dock', bot:'bot_2'})">Dock</button>
          <button class="danger" onclick="sendCmd({cmd:'stop_bot', bot:'bot_2'})">Stop</button>
        </div>
        <div class="dispatch-row">
          <b style="color:#fb923c;">EV-Bot 3 (Amber)</b>
          <select id="dest_bot_3"></select>
          <button onclick="startMission('bot_3')">Start</button>
          <button class="sec" onclick="sendCmd({cmd:'return_to_dock', bot:'bot_3'})">Dock</button>
          <button class="danger" onclick="sendCmd({cmd:'stop_bot', bot:'bot_3'})">Stop</button>
        </div>
      </div>
      <div style="display:flex;gap:6px;flex-wrap:wrap;margin-top:6px;">
        <button class="warn" onclick="sendCmd({cmd:'force_low_battery', bot:selectedBot})">Inject Low Battery (<span id="selBotLbl1">bot_1</span>)</button>
        <button class="danger" onclick="sendCmd({cmd:'thermal_anomaly', bot:selectedBot})">Inject Thermal Alert (<span id="selBotLbl2">bot_1</span>)</button>
        <button class="sec" onclick="sendCmd({cmd:'reset_batteries'})">Reset All Batteries</button>
      </div>
    </div>

    <div class="card">
      <h2>EV Battery Health &amp; Telemetry Monitor</h2>
      <div class="bots" id="botsGrid"></div>
    </div>

    <div class="card">
      <h2>Smart EV Charging Stations (Home &amp; Shared Docks)</h2>
      <div class="docks" id="docksGrid"></div>
    </div>

    <div class="card">
      <h2>AI Sign Detections (YOLOv8) &amp; Mission Event Log</h2>
      <div class="log" id="signLog" style="margin-bottom:6px;">No signs detected yet...</div>
      <div class="log" id="eventLog"></div>
    </div>
  </div>
</div>

<script>
let selectedBot = 'bot_1';
let destPopulated = false;
const mapImg = new Image();
mapImg.src = '/map.png';

// Campus crop covering Main Gate, Docks, Admin, Sports, Auditorium, Workshop, Library
const VIEW = { xmin: -115, xmax: 105, ymin: -125, ymax: 75 };
const FULL = { x0: -180, y1: 260, res: 0.25 };

function worldToCanvas(wx, wy, cw, ch) {
  const u = (wx - VIEW.xmin) / (VIEW.xmax - VIEW.xmin);
  const v = (VIEW.ymax - wy) / (VIEW.ymax - VIEW.ymin);
  return [u * cw, v * ch];
}

function selectBot(ns) {
  selectedBot = ns;
  ['bot_1', 'bot_2', 'bot_3'].forEach(b => {
    const el = document.getElementById('tab_' + b);
    el.className = (b === ns) ? 'active-tab' : 'sec';
  });
  document.getElementById('selBotLbl1').textContent = ns;
  document.getElementById('selBotLbl2').textContent = ns;
}

function startMission(ns) {
  const dest = document.getElementById('dest_' + ns).value;
  sendCmd({ cmd: 'start_mission', bot: ns, destination: dest });
  selectBot(ns);
}

function sendCmd(payload) {
  fetch('/api/command', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(payload)
  });
}

function drawMap(telemetry, lidars) {
  const canvas = document.getElementById('mapCanvas');
  const ctx = canvas.getContext('2d');
  const cw = canvas.width, ch = canvas.height;
  ctx.clearRect(0, 0, cw, ch);

  if (mapImg.complete && mapImg.naturalWidth > 0) {
    const sx = (VIEW.xmin - FULL.x0) / FULL.res;
    const sy = (FULL.y1 - VIEW.ymax) / FULL.res;
    const sw = (VIEW.xmax - VIEW.xmin) / FULL.res;
    const sh = (VIEW.ymax - VIEW.ymin) / FULL.res;
    ctx.drawImage(mapImg, sx, sy, sw, sh, 0, 0, cw, ch);
  }
  if (!telemetry || !telemetry.robots) return;

  // Draw stored pre-built road network lightly
  if (telemetry.road_nodes && telemetry.road_edges) {
    ctx.strokeStyle = 'rgba(100, 116, 139, 0.35)';
    ctx.lineWidth = 2;
    telemetry.road_edges.forEach(([u, v]) => {
      const pu = telemetry.road_nodes[u], pv = telemetry.road_nodes[v];
      if (!pu || !pv) return;
      const [x1, y1] = worldToCanvas(pu[0], pu[1], cw, ch);
      const [x2, y2] = worldToCanvas(pv[0], pv[1], cw, ch);
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    });
  }

  // Draw Building Names on Pre-Built Map
  if (telemetry.buildings) {
    ctx.font = 'bold 10px sans-serif';
    ctx.textAlign = 'center';
    telemetry.buildings.forEach(b => {
      if (b.x < VIEW.xmin || b.x > VIEW.xmax || b.y < VIEW.ymin || b.y > VIEW.ymax) return;
      const [bx, by] = worldToCanvas(b.x, b.y, cw, ch);
      ctx.fillStyle = 'rgba(15, 23, 42, 0.78)';
      const w = ctx.measureText(b.name).width + 8;
      ctx.fillRect(bx - w/2, by - 9, w, 15);
      ctx.fillStyle = '#e2e8f0';
      ctx.fillText(b.name, bx, by + 2);
    });
    ctx.textAlign = 'left';
  }

  // Draw EV Charging Docks
  Object.values(telemetry.docks).forEach(d => {
    const [cx, cy] = worldToCanvas(d.x, d.y, cw, ch);
    ctx.fillStyle = d.status === 'FREE' ? '#16a34a' : (d.status === 'CHARGING' ? '#0284c7' : (d.status === 'RESERVED' ? '#d97706' : '#475569'));
    ctx.fillRect(cx - 10, cy - 10, 20, 20);
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 2;
    ctx.strokeRect(cx - 10, cy - 10, 20, 20);
    ctx.fillStyle = '#0f172a';
    ctx.font = 'bold 10px sans-serif';
    ctx.fillText('⚡' + d.dock_id.toUpperCase(), cx + 12, cy + 3);
  });

  // Draw Planned Routes + Trails + Live Robots
  Object.values(telemetry.robots).forEach(rb => {
    if (rb.planned_coords && rb.planned_coords.length > 1) {
      ctx.save();
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      rb.planned_coords.forEach((pt, idx) => {
        const [px, py] = worldToCanvas(pt[0], pt[1], cw, ch);
        if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = '#06b6d4';
      ctx.lineWidth = 2.5;
      ctx.stroke();
      ctx.restore();
    }

    if (rb.trail && rb.trail.length > 1) {
      ctx.beginPath();
      rb.trail.forEach((pt, idx) => {
        const [px, py] = worldToCanvas(pt[0], pt[1], cw, ch);
        if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = rb.color;
      ctx.lineWidth = 2.5;
      ctx.stroke();
    }

    // Live LiDAR points overlaid for selectedBot
    if (rb.ns === selectedBot && lidars && lidars[rb.ns] && lidars[rb.ns].pts) {
      const c = Math.cos(rb.yaw), s = Math.sin(rb.yaw);
      ctx.fillStyle = '#10b981';
      lidars[rb.ns].pts.forEach(([lx, ly]) => {
        const wx = rb.x + lx * c - ly * s;
        const wy = rb.y + lx * s + ly * c;
        const [px, py] = worldToCanvas(wx, wy, cw, ch);
        ctx.fillRect(px - 1.5, py - 1.5, 3, 3);
      });
    }

    const [rx, ry] = worldToCanvas(rb.x, rb.y, cw, ch);
    ctx.beginPath();
    ctx.arc(rx, ry, 8, 0, Math.PI * 2);
    ctx.fillStyle = rb.color;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = rb.thermal_alert ? '#ef4444' : '#ffffff';
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(rx + Math.cos(rb.yaw) * 14, ry - Math.sin(rb.yaw) * 14);
    ctx.strokeStyle = '#111827';
    ctx.lineWidth = 2.5;
    ctx.stroke();

    ctx.fillStyle = '#0f172a';
    ctx.font = 'bold 10px sans-serif';
    ctx.fillText(`${rb.ns} (${rb.soc.toFixed(0)}%)`, rx + 10, ry - 4);
  });
}

function drawLidarRadar(lidarData) {
  const canvas = document.getElementById('lidarCanvas');
  const ctx = canvas.getContext('2d');
  const cw = canvas.width, ch = canvas.height;
  const cx = cw / 2, cy = ch / 2;
  const scale = 6.0; // 15m radius fits nicely

  ctx.clearRect(0, 0, cw, ch);
  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;
  [4, 8, 12, 16].forEach(r => {
    ctx.beginPath(); ctx.arc(cx, cy, r * scale, 0, Math.PI * 2); ctx.stroke();
  });
  ctx.beginPath(); ctx.moveTo(cx, 0); ctx.lineTo(cx, ch); ctx.moveTo(0, cy); ctx.lineTo(cw, cy); ctx.stroke();

  // Bot icon facing UP (+X in robot frame)
  ctx.fillStyle = '#38bdf8';
  ctx.beginPath();
  ctx.moveTo(cx, cy - 8); ctx.lineTo(cx - 5, cy + 6); ctx.lineTo(cx + 5, cy + 6); ctx.closePath(); ctx.fill();

  if (!lidarData || !lidarData.pts) {
    document.getElementById('lidarStats').textContent = `${selectedBot}: Waiting for /scan`;
    return;
  }

  ctx.fillStyle = '#22c55e';
  lidarData.pts.forEach(([lx, ly]) => {
    // Robot forward (+lx) -> screen UP (-y), robot left (+ly) -> screen LEFT (-x)
    const sx = cx - ly * scale;
    const sy = cy - lx * scale;
    ctx.fillRect(sx - 1.5, sy - 1.5, 3, 3);
  });
  document.getElementById('lidarStats').textContent =
    `${selectedBot.toUpperCase()} LiDAR: ${lidarData.hits} hits | Min obstacle: ${lidarData.min_dist ?? '-'} m`;
}

function updateUI(data) {
  const t = data.telemetry;
  const v = data.vision;
  const lidars = data.lidars || {};

  if (t && t.destinations && !destPopulated) {
    destPopulated = true;
    const opts = t.destinations.map(d => `<option value="${d.id}">${d.label}</option>`).join('');
    ['bot_1', 'bot_2', 'bot_3'].forEach((b, idx) => {
      const sel = document.getElementById('dest_' + b);
      sel.innerHTML = opts;
      if (t.destinations[idx % t.destinations.length]) {
        sel.value = t.destinations[idx % t.destinations.length].id;
      }
    });
  }

  if (t && t.robots) {
    drawMap(t, lidars);
    document.getElementById('botsGrid').innerHTML = Object.values(t.robots).map(rb => {
      const barColor = rb.soc < 25 ? '#ef4444' : (rb.soc < 50 ? '#f59e0b' : '#22c55e');
      const pillCls = rb.thermal_alert ? 'ALERT' : (rb.state === 'CHARGING' ? 'CHARGING' : (rb.state === 'DOCKED_IDLE' ? 'OCCUPIED' : 'FREE'));
      return `<div class="bot-card">
        <div class="bot-title">
          <span style="color:${rb.color}">${rb.label}</span>
          <span class="status-pill ${pillCls}">${rb.thermal_alert ? 'THERMAL!' : rb.state}</span>
        </div>
        <div class="bar-bg"><div class="bar-fill" style="width:${rb.soc}%; background:${barColor}"></div></div>
        <div class="metrics">
          SoC: <b>${rb.soc.toFixed(1)}%</b> | <b>${rb.voltage} V</b><br/>
          Curr: <b>${rb.current} A</b> | Temp: <b>${rb.temp_c}°C</b><br/>
          Dist: <b>${rb.dist_m} m</b> | Spd: <b>${rb.speed} m/s</b><br/>
          Target: <b>${rb.target_name || '-'}</b>
        </div>
      </div>`;
    }).join('');

    document.getElementById('docksGrid').innerHTML = Object.values(t.docks).map(d => `
      <div class="dock-card">
        <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:4px;">
          <b>${d.label}</b>
          <span class="status-pill ${d.status}">${d.status}</span>
        </div>
        <div class="metrics">Occupant: <b>${d.occupant || 'Empty'}</b></div>
      </div>`).join('');

    document.getElementById('eventLog').innerHTML = (t.alerts || []).map(a =>
      `<div>[${a.ts}] <b>${a.source}</b>: ${a.message}</div>`
    ).join('');
  }

  drawLidarRadar(lidars[selectedBot]);

  if (v) {
    const foundIds = new Set((v.aruco_verified || []).map(a => a.id));
    document.getElementById('arucoRow').innerHTML = [24, 25, 26, 27].map(id => {
      const ok = foundIds.has(id);
      const info = (v.aruco_verified || []).find(a => a.id === id);
      return `<div class="aruco-pill ${ok ? 'ok' : ''}">ArUco #${id} ${ok ? '✓ (' + info.bot + ')' : 'Pending'}</div>`;
    }).join('');

    if (v.sign_events && v.sign_events.length) {
      document.getElementById('signLog').innerHTML = v.sign_events.map(s =>
        `<div>[${s.ts}] <b>${s.bot}</b> classified <b>${s.label}</b> (${(s.conf * 100).toFixed(0)}%)</div>`
      ).join('');
    }
  }
}

setInterval(() => {
  fetch('/api/state').then(r => r.json()).then(updateUI).catch(() => {});
}, 350);

setInterval(() => {
  document.getElementById('camFeed').src = `/api/camera?bot=${selectedBot}&t=${Date.now()}`;
}, 280);
</script>
</body>
</html>
"""


class DashboardNode(Node):
    def __init__(self):
        super().__init__("fleet_dashboard")
        self.telemetry = {}
        self.vision = {}
        self.lidars = {}
        self.cam_jpegs = {}
        self.lock = threading.Lock()
        self.cmd_pub = self.create_publisher(String, "/fleet/command", 10)
        self.create_subscription(String, "/fleet/telemetry", self._tel_cb, 10)
        self.create_subscription(String, "/fleet/vision_events", self._vis_cb, 10)

        for ns in ("bot_1", "bot_2", "bot_3"):
            self.create_subscription(
                CompressedImage,
                f"/fleet/cam/{ns}",
                lambda msg, b=ns: self._cam_cb(b, msg),
                2,
            )
            self.create_subscription(
                String,
                f"/fleet/lidar/{ns}",
                lambda msg, b=ns: self._lidar_cb(b, msg),
                5,
            )

        buf = io.BytesIO()
        if os.path.exists(MAP_PGM):
            Image.open(MAP_PGM).convert("RGB").save(buf, format="PNG")
        self.map_png = buf.getvalue()

    def _tel_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.telemetry = data
        except Exception:
            pass

    def _vis_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.vision = data
        except Exception:
            pass

    def _cam_cb(self, ns: str, msg: CompressedImage):
        with self.lock:
            self.cam_jpegs[ns] = bytes(msg.data)

    def _lidar_cb(self, ns: str, msg: String):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.lidars[ns] = data
        except Exception:
            pass

    def send_command(self, raw_json: str):
        m = String()
        m.data = raw_json
        self.cmd_pub.publish(m)


def make_handler(node: DashboardNode):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            parsed = urlparse(self.path)
            if parsed.path == "/":
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif parsed.path == "/map.png":
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Content-Length", str(len(node.map_png)))
                self.end_headers()
                self.wfile.write(node.map_png)
            elif parsed.path == "/api/camera":
                qs = parse_qs(parsed.query)
                bot = qs.get("bot", ["bot_1"])[0]
                with node.lock:
                    jpg = node.cam_jpegs.get(bot)
                if jpg:
                    self.send_response(200)
                    self.send_header("Content-Type", "image/jpeg")
                    self.send_header("Cache-Control", "no-store")
                    self.send_header("Content-Length", str(len(jpg)))
                    self.end_headers()
                    self.wfile.write(jpg)
                else:
                    self.send_response(204)
                    self.end_headers()
            elif parsed.path == "/api/state":
                with node.lock:
                    payload = json.dumps({
                        "telemetry": node.telemetry,
                        "vision": node.vision,
                        "lidars": node.lidars,
                    }).encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(payload)))
                self.end_headers()
                self.wfile.write(payload)
            else:
                self.send_response(404)
                self.end_headers()

        def do_POST(self):
            if self.path == "/api/command":
                length = int(self.headers.get("Content-Length", "0"))
                raw = self.rfile.read(length).decode("utf-8")
                node.send_command(raw)
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.end_headers()
                self.wfile.write(b'{"ok":true}')
            else:
                self.send_response(404)
                self.end_headers()

    return Handler


def main(args=None):
    rclpy.init(args=args)
    node = DashboardNode()
    server = ThreadingHTTPServer(("0.0.0.0", 8088), make_handler(node))
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    node.get_logger().info("Fleet Dashboard running at http://localhost:8088")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
