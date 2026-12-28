#!/usr/bin/env python3
import io
import json
import os
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np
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
<title>Smart Campus EV Fleet &amp; Coordination Digital Twin — Team ?</title>
<style>
  :root {
    --bg: #f1f5f9;
    --card: #ffffff;
    --surface: #f8fafc;
    --border: #cbd5e1;
    --border-soft: #e2e8f0;
    --text: #0f172a;
    --muted: #475569;
    --navy: #003087;
    --blue: #2563eb;
    --green: #16a34a;
    --amber: #d97706;
    --red: #dc2626;
  }
  * { box-sizing: border-box; font-family: 'Inter', 'Segoe UI', system-ui, -apple-system, sans-serif; }
  html, body { height: 100vh; width: 100vw; margin: 0; overflow: hidden; background: var(--bg); color: var(--text); }
  body { display: flex; flex-direction: column; padding: 8px 10px; gap: 8px; }

  header {
    height: 44px; flex-shrink: 0;
    display: flex; justify-content: space-between; align-items: center; gap: 10px;
    padding: 0 14px; background: var(--card); border: 1px solid var(--border);
    border-radius: 10px; box-shadow: 0 1px 3px rgba(15,23,42,0.06);
  }
  .brand { display: flex; align-items: center; gap: 10px; }
  .brand-logo {
    width: 26px; height: 26px; border-radius: 7px; background: var(--navy); color: #fff;
    display: flex; align-items: center; justify-content: center; font-weight: 800; font-size: 13px;
  }
  h1 { font-size: 13.5px; font-weight: 700; margin: 0; color: var(--navy); letter-spacing: -0.01em; white-space: nowrap; }
  .team-pill {
    padding: 3px 10px; border-radius: 999px; font-size: 11px; font-weight: 700; white-space: nowrap;
    background: #dbeafe; color: var(--navy); border: 1px solid #93c5fd;
  }
  .kpi-strip { display: flex; align-items: center; gap: 6px; font-size: 10.5px; flex-wrap: nowrap; }
  .kpi { background: var(--surface); border: 1px solid var(--border-soft); border-radius: 999px; padding: 3px 9px; color: var(--muted); font-weight: 600; white-space: nowrap; }
  .kpi b { color: var(--text); }
  .kpi.ok { background: #dcfce7; border-color: #86efac; color: #166534; }

  .workspace {
    flex: 1; min-height: 0;
    display: grid; grid-template-columns: 292px minmax(0, 1fr) 392px; gap: 8px;
  }
  .col { display: flex; flex-direction: column; gap: 8px; min-height: 0; }
  .card {
    background: var(--card); border: 1px solid var(--border); border-radius: 10px;
    padding: 8px 10px; box-shadow: 0 1px 3px rgba(15,23,42,0.04);
    display: flex; flex-direction: column; min-height: 0;
  }
  .card-hdr {
    display: flex; justify-content: space-between; align-items: center; gap: 6px;
    margin-bottom: 6px; flex-shrink: 0; border-bottom: 1px solid var(--border-soft); padding-bottom: 5px;
  }
  .card-hdr h2 {
    font-size: 11px; font-weight: 800; margin: 0; color: var(--navy);
    text-transform: uppercase; letter-spacing: 0.04em;
  }
  .sub-hint { font-size: 10px; color: var(--muted); font-weight: 500; }

  button {
    background: var(--blue); color: #fff; border: none; padding: 5px 9px; border-radius: 6px;
    cursor: pointer; font-size: 11px; font-weight: 600; transition: filter 0.15s; white-space: nowrap;
  }
  button:hover { filter: brightness(0.92); }
  button.navy { background: var(--navy); }
  button.green { background: var(--green); }
  button.amber { background: #d97706; }
  button.red { background: var(--red); }
  button.outline { background: var(--surface); color: var(--text); border: 1px solid var(--border); }
  button.outline.active-tab { background: #dbeafe; color: var(--navy); border-color: var(--blue); font-weight: 700; }
  button:disabled { opacity: 0.45; cursor: not-allowed; }

  /* Left Column: Building Request List */
  .bldg-list { flex: 1; min-height: 0; display: flex; flex-direction: column; gap: 5px; overflow-y: auto; }
  .bldg-row {
    border: 1px solid var(--border-soft); background: var(--surface); border-radius: 8px;
    padding: 6px 8px; display: flex; justify-content: space-between; align-items: center; gap: 6px;
    transition: border-color 0.15s, background 0.15s;
  }
  .bldg-row:hover { border-color: #93c5fd; background: #eff6ff; }
  .bldg-row.busy { border-color: #93c5fd; background: #eff6ff; }
  .bldg-row.serving { border-color: #86efac; background: #f0fdf4; }
  .bldg-row.queued { border-color: #fcd34d; background: #fffbeb; }
  .bldg-info { min-width: 0; flex: 1; }
  .bldg-name { font-size: 11.5px; font-weight: 700; color: var(--text); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }
  .bldg-meta { font-size: 10px; color: var(--muted); margin-top: 2px; display: flex; align-items: center; gap: 5px; }

  .pill { display: inline-block; padding: 1px 6px; border-radius: 999px; font-size: 9.5px; font-weight: 700; border: 1px solid transparent; white-space: nowrap; }
  .pill-IDLE, .pill-FREE { background: #dcfce7; color: #166534; border-color: #bbf7d0; }
  .pill-DISPATCHED, .pill-CHARGING, .pill-NAVIGATING { background: #dbeafe; color: #1e40af; border-color: #bfdbfe; }
  .pill-SERVING, .pill-ARRIVED { background: #d1fae5; color: #065f46; border-color: #a7f3d0; }
  .pill-QUEUED, .pill-RESERVED, .pill-YIELD { background: #fef3c7; color: #92400e; border-color: #fde68a; }
  .pill-OCCUPIED, .pill-DOCKED_IDLE { background: #e2e8f0; color: #334155; border-color: #cbd5e1; }
  .pill-ALERT { background: #fee2e2; color: #991b1b; border-color: #fecaca; }

  .controls-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 5px; }

  /* Center Column: Interactive Map + Docks */
  .map-wrap {
    flex: 1; min-height: 0; background: #f8fafc; border: 1px solid var(--border-soft);
    border-radius: 8px; display: flex; align-items: center; justify-content: center; overflow: hidden; position: relative;
  }
  #mapCanvas { max-width: 100%; max-height: 100%; width: auto; height: 100%; display: block; cursor: pointer; background: #ffffff; }
  .docks-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 6px; flex-shrink: 0; }
  .dock-card {
    background: var(--surface); border: 1px solid var(--border-soft); border-radius: 8px;
    padding: 6px 8px; font-size: 10.5px;
  }

  /* Right Column: Fleet BMS + Sensors + Log */
  .bots-stack { display: flex; flex-direction: column; gap: 5px; flex-shrink: 0; }
  .bot-card {
    background: var(--surface); border: 1px solid var(--border-soft); border-radius: 8px;
    padding: 6px 8px; cursor: pointer; transition: border-color 0.15s, background 0.15s;
  }
  .bot-card.selected { border-color: var(--navy); background: #eff6ff; box-shadow: inset 3px 0 0 var(--navy); }
  .bot-top { display: flex; justify-content: space-between; align-items: center; gap: 6px; font-size: 11.5px; font-weight: 700; }
  .bar-bg { width: 100%; height: 6px; background: #e2e8f0; border-radius: 99px; overflow: hidden; margin: 4px 0; }
  .bar-fill { height: 100%; transition: width 0.3s; }
  .bot-sub { display: flex; justify-content: space-between; align-items: center; font-size: 10px; color: var(--muted); gap: 6px; }
  .bot-sub b { color: var(--text); }

  .sensor-row { display: grid; grid-template-columns: 1.12fr 1fr; gap: 8px; align-items: stretch; height: 132px; flex-shrink: 0; }
  .cam-img {
    width: 100%; height: 100%; border-radius: 7px; border: 1px solid var(--border-soft);
    background: #f8fafc; object-fit: contain; display: block;
  }
  .lidar-box { display: flex; flex-direction: column; height: 100%; min-height: 0; overflow: hidden; }
  #lidarCanvas {
    width: 100%; height: calc(100% - 21px); border-radius: 7px; border: 1px solid var(--border-soft);
    background: #f8fafc; display: block;
  }
  .aruco-row { display: flex; gap: 4px; flex-wrap: nowrap; margin-top: 5px; flex-shrink: 0; }
  .aruco-pill {
    flex: 1; text-align: center; padding: 2px 4px; border-radius: 5px; font-size: 9.5px; font-weight: 600;
    border: 1px solid var(--border-soft); background: var(--surface); color: var(--muted);
  }
  .aruco-pill.ok { background: #dcfce7; border-color: #86efac; color: #166534; }

  .log-box {
    flex: 1; min-height: 0; overflow-y: auto; background: var(--surface); border: 1px solid var(--border-soft);
    border-radius: 7px; padding: 5px 7px; font-family: 'JetBrains Mono', ui-monospace, monospace;
    font-size: 10px; line-height: 1.42; color: #1e293b;
  }
  .log-entry { border-bottom: 1px dashed #e2e8f0; padding: 2px 0; }
  .log-entry:last-child { border-bottom: none; }
</style>
</head>
<body>

<header>
  <div class="brand">
    <div class="brand-logo">EV</div>
    <h1>Campus EV Fleet &amp; Coordination Twin</h1>
    <span class="team-pill">Team ?</span>
  </div>
  <div class="kpi-strip">
    <span class="kpi">Free Bots: <b id="kpiFree">3/3</b></span>
    <span class="kpi">Active: <b id="kpiActive">0</b></span>
    <span class="kpi">Queued: <b id="kpiQueued">0</b></span>
    <span class="kpi ok">Collision Guard: <b>20 Hz ACTIVE</b></span>
    <button class="navy" onclick="sendCmd({cmd:'dispatch_demo_wave'})" title="Call 3 different buildings at once to test multi-robot allocation & collision avoidance">Call 3 Buildings (Demo)</button>
    <button class="outline" onclick="sendCmd({cmd:'reset_batteries'})">Reset Fleet</button>
  </div>
</header>

<div class="workspace">
  <!-- COLUMN 1: BUILDING REQUEST DISPATCHER -->
  <div class="col">
    <div class="card" style="flex:1;">
      <div class="card-hdr">
        <h2>Campus Building Requests</h2>
        <span class="sub-hint">Auto-assigns closest free EV</span>
      </div>
      <div class="bldg-list" id="buildingList">
        <div class="sub-hint">Waiting for coordinator telemetry...</div>
      </div>
    </div>

    <div class="card" style="flex-shrink:0;">
      <div class="card-hdr">
        <h2>Fleet &amp; Safety Controls (<span id="selBotLbl">bot_1</span>)</h2>
        <span class="sub-hint">Judge fault drills</span>
      </div>
      <div class="controls-grid">
        <button class="amber" onclick="sendCmd({cmd:'force_low_battery', bot:selectedBot})">Low SoC (&lt;20%)</button>
        <button class="red" onclick="sendCmd({cmd:'thermal_anomaly', bot:selectedBot})">Thermal Alert</button>
        <button class="outline" onclick="sendCmd({cmd:'return_to_dock', bot:selectedBot})">Recall to Dock</button>
        <button class="outline" onclick="sendCmd({cmd:'stop_bot', bot:selectedBot})">Pause Selected</button>
      </div>
    </div>
  </div>

  <!-- COLUMN 2: INTERACTIVE DIGITAL TWIN MAP + EV DOCKS -->
  <div class="col">
    <div class="card" style="flex:1;">
      <div class="card-hdr">
        <h2>Live Pre-Built Campus Map &amp; Coordination Twin</h2>
        <span class="sub-hint">Click any building badge to request · Cyan = Path · Circle = Safety Halo</span>
      </div>
      <div class="map-wrap">
        <canvas id="mapCanvas" width="780" height="700"></canvas>
      </div>
    </div>

    <div class="card" style="flex-shrink:0; padding: 7px 10px;">
      <div class="card-hdr" style="margin-bottom:5px; padding-bottom:3px;">
        <h2>Smart EV Charging Docks (Auto-Reservation)</h2>
        <span class="sub-hint">Distance-locked charging (&le;0.45 m)</span>
      </div>
      <div class="docks-grid" id="docksGrid"></div>
    </div>
  </div>

  <!-- COLUMN 3: BMS VITALS + SENSORS + COORDINATOR LOG -->
  <div class="col">
    <div class="card" style="flex-shrink:0;">
      <div class="card-hdr">
        <h2>EV Battery Health &amp; Fleet Status</h2>
        <span class="sub-hint">Click row to inspect sensor</span>
      </div>
      <div class="bots-stack" id="botsGrid"></div>
    </div>

    <div class="card" style="flex-shrink:0;">
      <div class="card-hdr">
        <h2>Sensor &amp; AI Vision (<span id="sensorBotTitle">EV-BOT 1</span>)</h2>
        <span style="display:flex;gap:4px;">
          <button id="tab_bot_1" class="outline active-tab" style="padding:2px 7px;font-size:10px;" onclick="selectBot('bot_1')">Bot 1</button>
          <button id="tab_bot_2" class="outline" style="padding:2px 7px;font-size:10px;" onclick="selectBot('bot_2')">Bot 2</button>
          <button id="tab_bot_3" class="outline" style="padding:2px 7px;font-size:10px;" onclick="selectBot('bot_3')">Bot 3</button>
        </span>
      </div>
      <div class="sensor-row">
        <img id="camFeed" class="cam-img" src="/api/camera?bot=bot_1" alt="Live Camera"/>
        <div class="lidar-box">
          <canvas id="lidarCanvas" width="220" height="104"></canvas>
          <div id="lidarStats" class="sub-hint" style="text-align:center;margin-top:3px;white-space:nowrap;font-size:9.5px;overflow:hidden;">LiDAR waiting...</div>
        </div>
      </div>
      <div class="aruco-row" id="arucoRow"></div>
    </div>

    <div class="card" style="flex:1;">
      <div class="card-hdr">
        <h2>Coordinator, Yielding &amp; Sign Detection Log</h2>
        <span class="sub-hint" id="signTopBadge">Vision Ready</span>
      </div>
      <div class="log-box" id="eventLog"></div>
    </div>
  </div>
</div>

<script>
let selectedBot = 'bot_1';
let latestTelemetry = null;
const mapImg = new Image();
mapImg.src = '/map.png';

const VIEW = { xmin: -115, xmax: 105, ymin: -125, ymax: 75 };
const FULL = { x0: -180, y1: 260, res: 0.25 };

function worldToCanvas(wx, wy, cw, ch) {
  const u = (wx - VIEW.xmin) / (VIEW.xmax - VIEW.xmin);
  const v = (VIEW.ymax - wy) / (VIEW.ymax - VIEW.ymin);
  return [u * cw, v * ch];
}

function canvasToWorld(cx, cy, cw, ch) {
  const wx = VIEW.xmin + (cx / cw) * (VIEW.xmax - VIEW.xmin);
  const wy = VIEW.ymax - (cy / ch) * (VIEW.ymax - VIEW.ymin);
  return [wx, wy];
}

function selectBot(ns) {
  selectedBot = ns;
  ['bot_1', 'bot_2', 'bot_3'].forEach(b => {
    const el = document.getElementById('tab_' + b);
    el.className = (b === ns) ? 'outline active-tab' : 'outline';
  });
  document.getElementById('selBotLbl').textContent = ns;
  document.getElementById('sensorBotTitle').textContent = ns.replace('_', '-').toUpperCase();
}

function requestBuilding(destId) {
  sendCmd({ cmd: 'request_building', destination: destId });
}

function sendCmd(payload) {
  fetch('/api/command', {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(payload)
  });
}

// Allow direct clicking on clickable destinations on the map canvas
document.getElementById('mapCanvas').addEventListener('click', (ev) => {
  if (!latestTelemetry || !latestTelemetry.destinations || !latestTelemetry.road_nodes) return;
  const canvas = ev.target;
  const rect = canvas.getBoundingClientRect();
  const cx = (ev.clientX - rect.left) * (canvas.width / rect.width);
  const cy = (ev.clientY - rect.top) * (canvas.height / rect.height);
  const [wx, wy] = canvasToWorld(cx, cy, canvas.width, canvas.height);

  let bestId = null, bestD = 12.0;
  latestTelemetry.destinations.forEach(d => {
    const pt = latestTelemetry.road_nodes[d.id];
    if (!pt) return;
    const dist = Math.hypot(wx - pt[0], wy - pt[1]);
    if (dist < bestD) { bestD = dist; bestId = d.id; }
  });
  if (bestId) requestBuilding(bestId);
});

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

  // Road graph network
  if (telemetry.road_nodes && telemetry.road_edges) {
    ctx.strokeStyle = 'rgba(100, 116, 139, 0.42)';
    ctx.lineWidth = 2.5;
    telemetry.road_edges.forEach(([u, v]) => {
      const pu = telemetry.road_nodes[u], pv = telemetry.road_nodes[v];
      if (!pu || !pv) return;
      const [x1, y1] = worldToCanvas(pu[0], pu[1], cw, ch);
      const [x2, y2] = worldToCanvas(pv[0], pv[1], cw, ch);
      ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    });
  }

  // Clickable Service Building Request Badges
  const reqMap = {};
  (telemetry.building_requests || []).forEach(r => { reqMap[r.id] = r; });

  const DEST_UI = {
    'Admin_Block_Front': ['Admin Block', 0, -16],
    'Main_Gate': ['Main Gate', 0, 18],
    'Sports_Complex_Plaza': ['Sports Complex', -32, -16],
    'Academic_East_Plaza': ['Academic Wing', 34, -16],
    'Workshop_Road_East': ['EV Workshop', 0, -16],
    'SW_EV_Parking': ['SW EV Plaza', -12, -15],
    'SE_EV_Parking': ['SE EV Plaza', 12, -15],
  };

  // Subtle background architectural labels for upper/outer buildings only (avoid duplicating clickable node tags)
  const HIDE_BG = new Set(['Main Gate & Security']);
  if (telemetry.buildings) {
    ctx.font = '600 9px Inter, sans-serif';
    ctx.textAlign = 'center';
    telemetry.buildings.forEach(b => {
      if (HIDE_BG.has(b.name)) return;
      if (b.x < VIEW.xmin || b.x > VIEW.xmax || b.y < VIEW.ymin || b.y > VIEW.ymax) return;
      const [bx, by] = worldToCanvas(b.x, b.y, cw, ch);
      ctx.fillStyle = 'rgba(71, 85, 105, 0.72)';
      ctx.fillText(b.name, bx, by);
    });
    ctx.textAlign = 'left';
  }

  if (telemetry.destinations && telemetry.road_nodes) {
    ctx.font = 'bold 9.5px Inter, sans-serif';
    ctx.textAlign = 'center';
    telemetry.destinations.forEach(d => {
      const pt = telemetry.road_nodes[d.id];
      if (!pt) return;
      const [bx, by] = worldToCanvas(pt[0], pt[1], cw, ch);
      const req = reqMap[d.id] || { status: 'IDLE' };
      const cfg = DEST_UI[d.id] || [d.label, 0, -15];
      const shortLbl = cfg[0], ox = cfg[1], oy = cfg[2];

      ctx.beginPath();
      ctx.arc(bx, by, 5, 0, Math.PI * 2);
      ctx.fillStyle = req.status === 'IDLE' ? '#003087' : (req.status === 'QUEUED' ? '#d97706' : '#16a34a');
      ctx.fill();
      ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 1.5; ctx.stroke();

      const tag = req.assigned_bot ? `${shortLbl} [${req.assigned_bot}]` : (req.status === 'QUEUED' ? `${shortLbl} [Q#${req.queue_pos}]` : shortLbl);
      const tw = ctx.measureText(tag).width + 10;
      const lx = bx + ox, ly = by + oy;
      ctx.fillStyle = req.status === 'IDLE' ? 'rgba(255,255,255,0.95)' : (req.status === 'QUEUED' ? '#fef3c7' : '#dcfce7');
      ctx.fillRect(lx - tw/2, ly - 10, tw, 15);
      ctx.strokeStyle = req.status === 'IDLE' ? '#003087' : (req.status === 'QUEUED' ? '#d97706' : '#16a34a');
      ctx.lineWidth = 1.2;
      ctx.strokeRect(lx - tw/2, ly - 10, tw, 15);
      ctx.fillStyle = '#0f172a';
      ctx.fillText(tag, lx, ly + 1);
    });
    ctx.textAlign = 'left';
  }

  // Charging Docks
  Object.values(telemetry.docks).forEach(d => {
    const [cx, cy] = worldToCanvas(d.x, d.y, cw, ch);
    ctx.fillStyle = d.status === 'FREE' ? '#16a34a' : (d.status === 'CHARGING' ? '#2563eb' : (d.status === 'RESERVED' ? '#d97706' : '#64748b'));
    ctx.fillRect(cx - 9, cy - 9, 18, 18);
    ctx.strokeStyle = '#ffffff'; ctx.lineWidth = 2; ctx.strokeRect(cx - 9, cy - 9, 18, 18);
    ctx.fillStyle = '#003087'; ctx.font = 'bold 9.5px Inter, sans-serif';
    ctx.fillText('⚡' + d.dock_id.toUpperCase(), cx + 11, cy + 3);
  });

  // Robots: safety halos + planned routes + trails + LiDAR + arrows
  const pxPerMeter = cw / (VIEW.xmax - VIEW.xmin);
  Object.values(telemetry.robots).forEach(rb => {
    if (rb.planned_coords && rb.planned_coords.length > 1) {
      ctx.save();
      ctx.setLineDash([6, 4]);
      ctx.beginPath();
      rb.planned_coords.forEach((pt, idx) => {
        const [px, py] = worldToCanvas(pt[0], pt[1], cw, ch);
        if (idx === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
      });
      ctx.strokeStyle = '#0284c7';
      ctx.lineWidth = 2.4;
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
      ctx.lineWidth = 2.2;
      ctx.stroke();
    }

    if (rb.ns === selectedBot && lidars && lidars[rb.ns] && lidars[rb.ns].pts) {
      const c = Math.cos(rb.yaw), s = Math.sin(rb.yaw);
      ctx.fillStyle = '#16a34a';
      lidars[rb.ns].pts.forEach(([lx, ly]) => {
        const wx = rb.x + lx * c - ly * s;
        const wy = rb.y + lx * s + ly * c;
        const [px, py] = worldToCanvas(wx, wy, cw, ch);
        ctx.fillRect(px - 1.5, py - 1.5, 3, 3);
      });
    }

    const [rx, ry] = worldToCanvas(rb.x, rb.y, cw, ch);

    // 2.4m Coordination Safety Halo when active
    if (rb.state !== 'DOCKED_IDLE' && rb.state !== 'CHARGING') {
      ctx.beginPath();
      ctx.arc(rx, ry, 2.4 * pxPerMeter, 0, Math.PI * 2);
      ctx.fillStyle = rb.yielding_to ? 'rgba(245, 158, 11, 0.16)' : 'rgba(37, 99, 235, 0.08)';
      ctx.fill();
      ctx.strokeStyle = rb.yielding_to ? '#d97706' : 'rgba(37, 99, 235, 0.45)';
      ctx.lineWidth = 1.2;
      ctx.stroke();
    }

    ctx.beginPath();
    ctx.arc(rx, ry, 8, 0, Math.PI * 2);
    ctx.fillStyle = rb.color;
    ctx.fill();
    ctx.lineWidth = 2;
    ctx.strokeStyle = rb.thermal_alert ? '#dc2626' : '#ffffff';
    ctx.stroke();

    ctx.beginPath();
    ctx.moveTo(rx, ry);
    ctx.lineTo(rx + Math.cos(rb.yaw) * 14, ry - Math.sin(rb.yaw) * 14);
    ctx.strokeStyle = '#0f172a';
    ctx.lineWidth = 2.5;
    ctx.stroke();

    const tag = rb.yielding_to ? `${rb.ns} [YIELD]` : `${rb.ns} (${rb.soc.toFixed(0)}%)`;
    ctx.fillStyle = rb.yielding_to ? '#b45309' : '#0f172a';
    ctx.font = 'bold 10px Inter, sans-serif';
    ctx.fillText(tag, rx + 10, ry - 4);
  });
}

function drawLidarRadar(lidarData) {
  const canvas = document.getElementById('lidarCanvas');
  const ctx = canvas.getContext('2d');
  const cw = canvas.width, ch = canvas.height;
  const cx = cw / 2, cy = ch / 2;
  const scale = 3.4;

  ctx.clearRect(0, 0, cw, ch);
  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(0, 0, cw, ch);

  ctx.strokeStyle = '#cbd5e1';
  ctx.lineWidth = 1;
  [4, 8, 12, 16].forEach(r => {
    ctx.beginPath(); ctx.arc(cx, cy, r * scale, 0, Math.PI * 2); ctx.stroke();
  });
  ctx.beginPath(); ctx.moveTo(cx, 0); ctx.lineTo(cx, ch); ctx.moveTo(0, cy); ctx.lineTo(cw, cy); ctx.stroke();

  ctx.fillStyle = '#003087';
  ctx.beginPath();
  ctx.moveTo(cx, cy - 7); ctx.lineTo(cx - 4.5, cy + 5); ctx.lineTo(cx + 4.5, cy + 5); ctx.closePath(); ctx.fill();

  if (!lidarData || !lidarData.pts) {
    document.getElementById('lidarStats').textContent = `${selectedBot}: Waiting for /scan`;
    return;
  }

  ctx.fillStyle = '#16a34a';
  lidarData.pts.forEach(([lx, ly]) => {
    const sx = cx - ly * scale;
    const sy = cy - lx * scale;
    ctx.fillRect(sx - 1.5, sy - 1.5, 3, 3);
  });
  document.getElementById('lidarStats').textContent =
    `Min clear: ${lidarData.min_dist ?? '-'} m · ${lidarData.hits} hits`;
}

function updateUI(data) {
  const t = data.telemetry;
  const v = data.vision;
  const lidars = data.lidars || {};
  latestTelemetry = t;

  if (t && t.robots) {
    drawMap(t, lidars);

    const robots = Object.values(t.robots);
    const freeCnt = robots.filter(r => r.state === 'DOCKED_IDLE' || r.state === 'ARRIVED').length;
    const activeCnt = robots.filter(r => !['DOCKED_IDLE', 'CHARGING'].includes(r.state)).length;
    const qCnt = (t.pending_queue || []).length;
    document.getElementById('kpiFree').textContent = `${freeCnt}/3`;
    document.getElementById('kpiActive').textContent = `${activeCnt}`;
    document.getElementById('kpiQueued').textContent = `${qCnt}`;

    // Building Service Requests Panel
    const breqs = t.building_requests || [];
    document.getElementById('buildingList').innerHTML = breqs.map(b => {
      const cls = b.status === 'SERVING' ? 'serving' : (b.status === 'QUEUED' ? 'queued' : (b.status === 'DISPATCHED' ? 'busy' : ''));
      const shortSt = b.status === 'DISPATCHED' ? 'EN ROUTE' : b.status;
      const pill = b.status === 'QUEUED' ? `QUEUED #${b.queue_pos}` : (b.assigned_bot ? `${shortSt} · ${b.assigned_bot}` : 'READY');
      const meta = b.est_dist_m ? `Route: ${b.est_dist_m} m` : 'Auto-pick closest EV';
      const busy = b.status !== 'IDLE';
      return `<div class="bldg-row ${cls}">
        <div class="bldg-info">
          <div class="bldg-name" title="${b.label}">${b.label}</div>
          <div class="bldg-meta">
            <span class="pill pill-${b.status}">${pill}</span>
            <span>${meta}</span>
          </div>
        </div>
        <button class="${busy ? 'outline' : ''}" ${busy ? 'disabled' : ''} onclick="requestBuilding('${b.id}')">
          ${busy ? 'Active' : 'Request EV'}
        </button>
      </div>`;
    }).join('');

    // Fleet Telemetry Cards
    document.getElementById('botsGrid').innerHTML = robots.map(rb => {
      const barColor = rb.soc < 25 ? '#dc2626' : (rb.soc < 50 ? '#d97706' : '#16a34a');
      const stateShow = rb.thermal_alert ? 'THERMAL!' : (rb.yielding_to ? `YIELD->${rb.yielding_to}` : rb.state);
      const pillCls = rb.thermal_alert ? 'ALERT' : (rb.yielding_to ? 'YIELD' : rb.state);
      const selCls = rb.ns === selectedBot ? 'selected' : '';
      return `<div class="bot-card ${selCls}" onclick="selectBot('${rb.ns}')">
        <div class="bot-top">
          <span style="display:flex;align-items:center;gap:6px;">
            <span style="width:9px;height:9px;border-radius:50%;background:${rb.color};display:inline-block;"></span>
            <span>${rb.label}</span>
          </span>
          <span class="pill pill-${pillCls}">${stateShow}</span>
        </div>
        <div class="bar-bg"><div class="bar-fill" style="width:${rb.soc}%; background:${barColor}"></div></div>
        <div class="bot-sub">
          <span>SoC: <b>${rb.soc.toFixed(1)}%</b> · <b>${rb.voltage}V</b> · <b>${rb.temp_c}°C</b></span>
          <span>Dist: <b>${rb.dist_m}m</b> · <b>${rb.speed}m/s</b></span>
        </div>
        <div class="bot-sub" style="margin-top:1px;">
          <span style="white-space:nowrap;overflow:hidden;text-overflow:ellipsis;">Task: <b>${rb.target_name || '-'}</b></span>
        </div>
      </div>`;
    }).join('');

    // Smart EV Charging Stations
    document.getElementById('docksGrid').innerHTML = Object.values(t.docks).map(d => `
      <div class="dock-card">
        <div style="display:flex;justify-content:space-between;align-items:center;margin-bottom:3px;">
          <b style="color:var(--navy);">${d.label}</b>
          <span class="pill pill-${d.status}">${d.status}</span>
        </div>
        <div class="sub-hint">Occupant: <b style="color:var(--text);">${d.occupant || 'Available'}</b></div>
      </div>`).join('');

    // Merged Coordinator + YOLO Log
    const signEntries = (v && v.sign_events) ? v.sign_events.map(s => ({
      ts: s.ts, src: s.bot + ' VISION', msg: `Sign ${s.label} (${(s.conf * 100).toFixed(0)}%)`
    })) : [];
    const coordEntries = (t.alerts || []).map(a => ({ ts: a.ts, src: a.source, msg: a.message }));
    const combined = [...coordEntries, ...signEntries].slice(0, 18);
    document.getElementById('eventLog').innerHTML = combined.map(e =>
      `<div class="log-entry">[${e.ts}] <b>${e.src}</b>: ${e.msg}</div>`
    ).join('');
  }

  drawLidarRadar(lidars[selectedBot]);

  if (v) {
    const foundIds = new Set((v.aruco_verified || []).map(a => a.id));
    document.getElementById('arucoRow').innerHTML = [24, 25, 26, 27].map(id => {
      const ok = foundIds.has(id);
      const info = (v.aruco_verified || []).find(a => a.id === id);
      return `<div class="aruco-pill ${ok ? 'ok' : ''}">#${id} ${ok ? '✓ ' + info.bot : 'Wait'}</div>`;
    }).join('');
    if (v.sign_events && v.sign_events.length) {
      const last = v.sign_events[0];
      document.getElementById('signTopBadge').textContent = `Last: ${last.bot} -> ${last.label}`;
    }
  }
}

setInterval(() => {
  fetch('/api/state').then(r => r.json()).then(updateUI).catch(() => {});
}, 320);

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
            gray = np.array(Image.open(MAP_PGM).convert("L"))
            # Render crisp architectural light map: free=white (#ffffff), walls=slate (#334155), unknown=#f1f5f9
            rgb = np.full((gray.shape[0], gray.shape[1], 3), [241, 245, 249], dtype=np.uint8)
            rgb[gray >= 230] = [255, 255, 255]
            rgb[gray < 128] = [51, 65, 85]
            Image.fromarray(rgb, mode="RGB").save(buf, format="PNG")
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
