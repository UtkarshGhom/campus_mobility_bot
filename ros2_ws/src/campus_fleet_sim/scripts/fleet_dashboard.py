#!/usr/bin/env python3
import io
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from PIL import Image
from rclpy.node import Node
from std_msgs.msg import String


MAP_PGM = "/home/utkarsh/ait_ws/AIT_Gazebo_SDF/maps/ait_campus.pgm"

HTML_PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8"/>
<title>Smart Campus EV Fleet & Battery Health Dashboard — Team ?</title>
<style>
  :root { --bg: #0b111b; --card: #131c2b; --border: #23324a; --text: #e6edf7; --muted: #8fa3bf; }
  * { box-sizing: border-box; font-family: 'Inter', system-ui, -apple-system, sans-serif; }
  body { margin: 0; background: var(--bg); color: var(--text); padding: 14px; }
  header { display: flex; justify-content: space-between; align-items: center; margin-bottom: 12px; padding: 10px 16px; background: var(--card); border: 1px solid var(--border); border-radius: 10px; }
  h1 { font-size: 18px; margin: 0; }
  .badge { padding: 4px 10px; border-radius: 999px; font-size: 12px; font-weight: 600; background: #16324f; color: #58b4ff; }
  .grid { display: grid; grid-template-columns: 1.15fr 1fr; gap: 14px; }
  .card { background: var(--card); border: 1px solid var(--border); border-radius: 10px; padding: 12px; margin-bottom: 12px; }
  .card h2 { font-size: 14px; margin: 0 0 10px 0; color: #9ec5fe; text-transform: uppercase; letter-spacing: 0.05em; }
  canvas { width: 100%; border-radius: 8px; border: 1px solid var(--border); background: #fff; display: block; }
  .bots { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; }
  .bot-card { background: #0f1724; border: 1px solid var(--border); border-radius: 8px; padding: 10px; }
  .bot-title { display: flex; justify-content: space-between; align-items: center; font-weight: 700; font-size: 13px; margin-bottom: 6px; }
  .bar-bg { width: 100%; height: 10px; background: #1f2b3d; border-radius: 99px; overflow: hidden; margin: 6px 0; }
  .bar-fill { height: 100%; transition: width 0.3s; }
  .metrics { font-size: 12px; color: var(--muted); line-height: 1.6; }
  .metrics b { color: var(--text); }
  .docks { display: grid; grid-template-columns: repeat(3, 1fr); gap: 10px; }
  .dock-card { background: #0f1724; border: 1px solid var(--border); border-radius: 8px; padding: 10px; font-size: 12px; }
  .status-pill { display: inline-block; padding: 2px 8px; border-radius: 999px; font-size: 11px; font-weight: 700; }
  .FREE { background: #123b26; color: #4ade80; }
  .RESERVED { background: #3f2e10; color: #fbbf24; }
  .CHARGING { background: #12304a; color: #38bdf8; }
  .ALERT { background: #4c141c; color: #f87171; }
  .controls { display: flex; flex-wrap: wrap; gap: 8px; }
  button { background: #1d4ed8; color: white; border: none; padding: 7px 11px; border-radius: 6px; cursor: pointer; font-size: 12px; font-weight: 600; }
  button.warn { background: #b45309; }
  button.danger { background: #b91c1c; }
  button.sec { background: #334155; }
  button:hover { opacity: 0.9; }
  .log { max-height: 135px; overflow-y: auto; font-size: 12px; font-family: monospace; background: #090e17; padding: 8px; border-radius: 6px; border: 1px solid var(--border); }
  .aruco-row { display: flex; gap: 8px; flex-wrap: wrap; margin-bottom: 8px; }
  .aruco-pill { padding: 4px 10px; border-radius: 6px; font-size: 12px; border: 1px solid var(--border); background: #0f1724; color: var(--muted); }
  .aruco-pill.ok { border-color: #22c55e; color: #4ade80; background: #0e2e1c; }
</style>
</head>
<body>
<header>
  <h1>⚡ Smart Campus EV Fleet &amp; Battery Health Command Center</h1>
  <span class="badge">Team ? · Digital Twin Live</span>
</header>

<div class="grid">
  <div>
    <div class="card">
      <h2>Live Campus Digital Twin Map (3-Bot Fleet + EV Docks)</h2>
      <canvas id="mapCanvas" width="760" height="720"></canvas>
    </div>
  </div>
  <div>
    <div class="card">
      <h2>EV Battery Health &amp; Telemetry Monitor</h2>
      <div class="bots" id="botsGrid"></div>
    </div>

    <div class="card">
      <h2>Smart EV Charging Slot Allocator</h2>
      <div class="docks" id="docksGrid"></div>
    </div>

    <div class="card">
      <h2>AI Vision · ArUco Checkpoints &amp; Sign Log</h2>
      <div class="aruco-row" id="arucoRow"></div>
      <div class="log" id="signLog">Waiting for camera detections...</div>
    </div>

    <div class="card">
      <h2>Live Judge Demo Controls</h2>
      <div class="controls">
        <button class="warn" onclick="sendCmd({cmd:'force_low_battery', bot:'bot_1'})">Low Battery: Bot 1</button>
        <button class="warn" onclick="sendCmd({cmd:'force_low_battery', bot:'bot_2'})">Low Battery: Bot 2</button>
        <button class="danger" onclick="sendCmd({cmd:'thermal_anomaly', bot:'bot_3'})">Thermal Alert: Bot 3</button>
        <button onclick="sendCmd({cmd:'send_goal', bot:'bot_1', waypoint:'Mid_Hub_West'})">Dispatch Bot 1 → Mid Hub</button>
        <button class="sec" onclick="sendCmd({cmd:'reset_batteries'})">Reset Batteries</button>
      </div>
    </div>

    <div class="card">
      <h2>Fleet Event Log</h2>
      <div class="log" id="eventLog"></div>
    </div>
  </div>
</div>

<script>
const mapImg = new Image();
mapImg.src = '/map.png';
// PGM full bounds: x in [-180, 180], y in [-170, 260], 1440x1720
// We render cropped view: x in [-145, 95], y in [-130, 145]
const VIEW = { xmin: -145, xmax: 95, ymin: -130, ymax: 145 };
const FULL = { x0: -180, y1: 260, res: 0.25 };

function worldToCanvas(wx, wy, cw, ch) {
  const u = (wx - VIEW.xmin) / (VIEW.xmax - VIEW.xmin);
  const v = (VIEW.ymax - wy) / (VIEW.ymax - VIEW.ymin);
  return [u * cw, v * ch];
}

function sendCmd(payload) {
  fetch('/api/command', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(payload)
  });
}

function drawMap(telemetry) {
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

  if (!telemetry || !telemetry.docks) return;

  // Draw EV Charging Docks
  Object.values(telemetry.docks).forEach(d => {
    const [cx, cy] = worldToCanvas(d.x, d.y, cw, ch);
    ctx.fillStyle = d.status === 'FREE' ? '#16a34a' : (d.status === 'CHARGING' ? '#0284c7' : '#d97706');
    ctx.fillRect(cx - 12, cy - 12, 24, 24);
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 2;
    ctx.strokeRect(cx - 12, cy - 12, 24, 24);
    ctx.fillStyle = '#000';
    ctx.font = 'bold 11px sans-serif';
    ctx.fillText('⚡ ' + d.dock_id.toUpperCase(), cx + 15, cy + 4);
  });

  // Draw Robots + Trails + Targets
  Object.values(telemetry.robots).forEach(rb => {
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
    const [rx, ry] = worldToCanvas(rb.x, rb.y, cw, ch);
    ctx.beginPath();
    ctx.arc(rx, ry, 9, 0, Math.PI * 2);
    ctx.fillStyle = rb.color;
    ctx.fill();
    ctx.lineWidth = 2.5;
    ctx.strokeStyle = rb.thermal_alert ? '#ef4444' : '#ffffff';
    ctx.stroke();

    // Heading tick
    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(rx + Math.cos(rb.yaw) * 15, ry - Math.sin(rb.yaw) * 15);
    ctx.strokeStyle = '#111827';
    ctx.lineWidth = 2.5;
    ctx.stroke();

    ctx.fillStyle = '#111827';
    ctx.font = 'bold 11px sans-serif';
    ctx.fillText(`${rb.ns} (${rb.soc.toFixed(0)}%)`, rx + 12, ry - 4);
  });
}

function updateUI(data) {
  const t = data.telemetry;
  const v = data.vision;
  if (t && t.robots) {
    drawMap(t);
    document.getElementById('botsGrid').innerHTML = Object.values(t.robots).map(rb => {
      const barColor = rb.soc < 25 ? '#ef4444' : (rb.soc < 50 ? '#f59e0b' : '#22c55e');
      return `<div class="bot-card">
        <div class="bot-title">
          <span style="color:${rb.color}">${rb.label}</span>
          <span class="status-pill ${rb.thermal_alert ? 'ALERT' : (rb.state === 'CHARGING' ? 'CHARGING' : 'FREE')}">${rb.thermal_alert ? 'THERMAL!' : rb.state}</span>
        </div>
        <div class="bar-bg"><div class="bar-fill" style="width:${rb.soc}%; background:${barColor}"></div></div>
        <div class="metrics">
          SoC: <b>${rb.soc.toFixed(1)}%</b> | <b>${rb.voltage} V</b><br/>
          Curr: <b>${rb.current} A</b> | Temp: <b>${rb.temp_c}°C</b><br/>
          SoH: <b>${rb.soh}%</b> | Spd: <b>${rb.speed} m/s</b><br/>
          Goal: <b>${rb.target_name || '-'}</b>
        </div>
      </div>`;
    }).join('');

    document.getElementById('docksGrid').innerHTML = Object.values(t.docks).map(d => `
      <div class="dock-card">
        <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:6px;">
          <b>${d.label}</b>
          <span class="status-pill ${d.status}">${d.status}</span>
        </div>
        <div class="metrics">
          Occupant: <b>${d.occupant || 'None'}</b><br/>
          Queue: <b>${d.queue.length ? d.queue.join(', ') : '0'}</b><br/>
          Est Wait: <b>${d.est_wait_s} s</b>
        </div>
      </div>`).join('');

    document.getElementById('eventLog').innerHTML = (t.alerts || []).map(a =>
      `<div>[${a.ts}] <b>${a.source}</b>: ${a.message}</div>`
    ).join('');
  }

  if (v) {
    const foundIds = new Set((v.aruco_verified || []).map(a => a.id));
    document.getElementById('arucoRow').innerHTML = [24, 25, 26, 27].map(id => {
      const ok = foundIds.has(id);
      const info = (v.aruco_verified || []).find(a => a.id === id);
      return `<div class="aruco-pill ${ok ? 'ok' : ''}">ArUco #${id} ${ok ? '✓ (' + info.bot + ')' : 'Pending'}</div>`;
    }).join('');

    if (v.sign_events && v.sign_events.length) {
      document.getElementById('signLog').innerHTML = v.sign_events.map(s =>
        `<div>[${s.ts}] <b>${s.bot}</b> detected <b>${s.label}</b> (${(s.conf * 100).toFixed(0)}%)</div>`
      ).join('');
    }
  }
}

setInterval(() => {
  fetch('/api/state').then(r => r.json()).then(updateUI).catch(() => {});
}, 500);
</script>
</body>
</html>
"""


class DashboardNode(Node):
    def __init__(self):
        super().__init__("fleet_dashboard")
        self.telemetry = {}
        self.vision = {}
        self.lock = threading.Lock()
        self.cmd_pub = self.create_publisher(String, "/fleet/command", 10)
        self.create_subscription(String, "/fleet/telemetry", self._tel_cb, 10)
        self.create_subscription(String, "/fleet/vision_events", self._vis_cb, 10)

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

    def send_command(self, raw_json: str):
        m = String()
        m.data = raw_json
        self.cmd_pub.publish(m)


def make_handler(node: DashboardNode):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            return

        def do_GET(self):
            if self.path == "/":
                body = HTML_PAGE.encode("utf-8")
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(body)))
                self.end_headers()
                self.wfile.write(body)
            elif self.path == "/map.png":
                self.send_response(200)
                self.send_header("Content-Type", "image/png")
                self.send_header("Content-Length", str(len(node.map_png)))
                self.end_headers()
                self.wfile.write(node.map_png)
            elif self.path == "/api/state":
                with node.lock:
                    payload = json.dumps({"telemetry": node.telemetry, "vision": node.vision}).encode("utf-8")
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
