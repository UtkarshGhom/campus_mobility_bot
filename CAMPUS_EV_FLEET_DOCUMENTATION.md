# Smart Campus EV Fleet & Autonomous Charging Simulation — Technical Guide

**Project Track:** Campus Smart Mobility · Smart EV Charging · Battery Health Monitoring · AI Route Planning  
**Team:** Team ?  
**Stack:** ROS 2 Humble · Gazebo Harmonic (`gz sim 8.14`) · Nav2 · `ros_gz_bridge` · YOLOv8 · OpenCV ArUco · Python Web Command Center

---

## Table of Contents

1. [Overview](#1-overview)
2. [System Architecture](#2-system-architecture)
3. [Repository & Package Structure](#3-repository--package-structure)
4. [Campus Digital Twin & 3D Gazebo Assets](#4-campus-digital-twin--3d-gazebo-assets)
5. [Robot Kinematics, Sensors & Localization](#5-robot-kinematics-sensors--localization)
6. [Pre-Built Campus Map & Structured Road Graph](#6-pre-built-campus-map--structured-road-graph)
7. [Mission, EV Battery & Smart Charging State Machine](#7-mission-ev-battery--smart-charging-state-machine)
8. [AI Vision Pipeline & Live Web Command Center](#8-ai-vision-pipeline--live-web-command-center)
9. [ROS 2 Topics, Actions & Command API](#9-ros-2-topics-actions--command-api)
10. [Build, Launch & Verification](#10-build-launch--verification)
11. [Verified End-to-End Benchmark Results](#11-verified-end-to-end-benchmark-results)
12. [Troubleshooting](#12-troubleshooting)

---

## 1. Overview

This simulation implements a complete, deterministic, multi-robot **Autonomous EV Campus Fleet** operating inside a 3D campus digital twin (`360 m × 430 m` Gazebo world). Unlike uncoordinated wandering demos, every robot follows a strict real-world operational lifecycle:

1. **Docked Standby on Launch:** All 3 EV robots (`bot_1`, `bot_2`, `bot_3`) spawn parked inside their respective EV charging docking stations (`dock_1`, `dock_2`, `dock_3`) at `100%` State of Charge (`DOCKED_IDLE`), drawing `0 A` with zero random movement.
2. **Operator Mission Dispatch:** From the live **Web Command Center** (`http://localhost:8088`), an operator selects a destination building for any individual robot (unassigned bots remain parked at their docks).
3. **Structured Road-Graph Routing:** A Dijkstra shortest-path planner computes an obstacle-free multi-hop path over the pre-built campus road network (`config/campus_map.json`) and draws the planned route on the Digital Twin map.
4. **Autonomous Undocking & Navigation:** The dispatched robot reverses smoothly onto the road (`UNDOCKING`), navigates hop-by-hop using Nav2 (`NavfnPlanner` + `DWBLocalPlanner`) with 360° LiDAR obstacle avoidance (`NAVIGATING`), and runs live YOLOv8 traffic-sign classification and ArUco checkpoint verification on its camera feed.
5. **Distance-Accurate EV BMS & Strict Auto-Charging:** Battery SoC drains strictly proportional to actual meters traveled plus active avionics load. Upon task completion (`ARRIVED`) — or immediately if low battery (`≤ 20%`) or a thermal fault (`58.5 °C`) occurs — the robot selects the optimal available EV charging dock, navigates to its bay entrance, performs closed-loop docking alignment (`DOCKING`), engages **`CHARGING` only once physically inside the dock pad (`dist ≤ 0.45 m`)**, recharges back to `100%`, and returns to `DOCKED_IDLE`.

---

## 2. System Architecture

```
┌──────────────────────────────────────────────────────────────────────────────┐
│                     GAZEBO HARMONIC (world_fleet.sdf)                        │
│  ┌──────────────────┐  ┌────────────────────────┐  ┌──────────────────────┐  │
│  │  ait_campus SDF  │  │ 3× EV Charging Docks   │  │ 5× Sign Boards (YOLO)│  │
│  │  (3D Campus Twin)│  │ (ev_dock_1..3 + LEDs)  │  │ 4× ArUco Posts 24-27 │  │
│  └──────────────────┘  └────────────────────────┘  └──────────────────────┘  │
│  ┌────────────────────────────────────────────────────────────────────────┐  │
│  │  3× Namespaced EV Bots: /bot_1 (Blue), /bot_2 (Green), /bot_3 (Amber)  │  │
│  │  • DiffDrive (centered 2WD + low-mu casters)                           │  │
│  │  • OdometryPublisher (exact map -> bot_i/base_link @ 50 Hz)            │  │
│  │  • 360° GPU LiDAR (z=0.42 m mast) · RGB Cam (640×480) · IMU (50 Hz)    │  │
│  └───────────────────────────────────┬────────────────────────────────────┘  │
└──────────────────────────────────────┼───────────────────────────────────────┘
                                       │ ros_gz_bridge (per-bot + /clock)
                                       ▼
┌──────────────────────────────────────────────────────────────────────────────┐
│                           ROS 2 HUMBLE MIDDLEWARE                            │
│  ┌──────────────────────────────┐   ┌─────────────────────────────────────┐  │
│  │ Shared map_server            │   │ 3× Namespaced Nav2 Stacks (/bot_i)  │  │
│  │ (maps/campus_clean.yaml)     │──▶│ • NavfnPlanner + DWBLocalPlanner    │  │
│  └──────────────────────────────┘   │ • Global & Local Costmaps (/scan)   │  │
│                                     └──────────────────▲──────────────────┘  │
│  ┌──────────────────────────────────────────┐          │ NavigateToPose      │
│  │ fleet_charging_manager.py                ├──────────┘                     │
│  │ • Pre-built road graph & Dijkstra router │                                │
│  │ • Distance-based EV BMS simulator        │◀── /fleet/command              │
│  │ • Smart dock allocator & strict docking  ├──▶ /fleet/telemetry            │
│  └──────────────────────────────────────────┘    /bot_i/battery_state        │
│                                                                              │
│  ┌──────────────────────────────────────────┐                                │
│  │ fleet_vision_monitor.py                  │──▶ /fleet/cam/bot_i (JPEG)     │
│  │ • YOLOv8 sign detector (weights/best.pt) │──▶ /fleet/lidar/bot_i (JSON)   │
│  │ • OpenCV ArUco DICT_4X4_50 (IDs 24–27)   │──▶ /fleet/vision_events       │
│  └──────────────────────────────────────────┘                                │
└──────────────────────────────────────┬───────────────────────────────────────┘
                                       │
                                       ▼
┌──────────────────────────────────────────────────────────────────────────────┐
│              fleet_dashboard.py (http://localhost:8088)                      │
│  • Pre-built campus map with building labels, road graph & planned route     │
│  • Per-bot destination dispatch, return-to-dock, stop & fault injection      │
│  • EV Battery Health cards (SoC, V, A, °C, SoH, distance) & dock statuses    │
│  • Live Sensor Inspector: annotated camera feed + 360° LiDAR polar radar     │
└──────────────────────────────────────────────────────────────────────────────┘
```

---

## 3. Repository & Package Structure

```text
AIT_Gazebo_SDF/
├── CAMPUSES / WORLDS
│   ├── world.sdf                         # Original base campus world (untouched)
│   ├── world_fleet.sdf                   # Active fleet world (campus + 3 docks + 5 signs + 4 ArUco)
│   ├── launch.sh                         # Original single-world Gazebo launcher
│   ├── launch_fleet.sh                   # Full fleet, Nav2, vision & dashboard launcher
│   ├── validate.sh                       # Static & headless Gazebo validation script
│   ├── spawn_points.yaml                 # Reference campus road coordinates
│   └── validation_report.md              # GLB-to-SDF conversion inspection notes
├── maps/
│   ├── ait_campus.pgm / .yaml            # Raw 0.25 m/px occupancy slice (0.1–1.5 m)
│   └── campus_clean.pgm / .yaml          # Nav2-hardened 1px-dilated map (1440×1720 px)
├── models/
│   ├── ait_campus/                       # Campus COLLADA visual/collision meshes & 31 PNG textures
│   ├── ev_charging_station/              # EV charging pad, induction coil, kiosk & solar canopy
│   ├── campus_textures/                  # Sign JPEGs & ArUco marker PNGs
│   ├── campus_sign_{forward,goal,left,right,rotate,stop}/
│   └── aruco_checkpoint_{24,25,26,27}/
└── ros2_ws/src/campus_fleet_sim/
    ├── CMakeLists.txt
    ├── package.xml
    ├── config/
    │   ├── campus_map.json               # Pre-built buildings, docks, road nodes, edges & goals
    │   └── nav2_params_template.yaml     # Per-robot Nav2 parameter template (__NS__ substituted)
    ├── launch/
    │   └── fleet_sim.launch.py           # Full Gazebo + bridges + map_server + 3× Nav2 + nodes
    ├── meshes/                           # Robot STL CAD meshes (base_link, wheels, sensors)
    ├── urdf/
    │   ├── ev_bot.urdf.xacro             # Top-level parameterized robot xacro
    │   ├── robot_core.xacro              # Chassis, color beacon, centered drive + passive casters
    │   ├── lidar.xacro                   # Raised GPU LiDAR mast (z=0.42 m above base_link)
    │   ├── sensors.xacro                 # RGB Camera + Gaussian-noise IMU
    │   └── gazebo_control.xacro          # DiffDrive + OdometryPublisher + JointStatePublisher
    ├── weights/
    │   └── best.pt                       # Custom-trained YOLOv8 6-class traffic sign weights
    └── scripts/
        ├── fleet_charging_manager.py     # Road-graph mission planner, BMS & charging controller
        ├── fleet_vision_monitor.py       # Multi-bot YOLOv8, ArUco & LiDAR stream processor
        └── fleet_dashboard.py            # Zero-dependency HTTP Digital Twin Command Center
```

---

## 4. Campus Digital Twin & 3D Gazebo Assets

### 4.1 Campus Mesh & Clean Occupancy Map
- **World geometry:** `models/ait_campus` (`166,482` visual triangles, `125,468` collision triangles + `1200 × 1200 m` flat ground collision box at `z = 0`).
- **Pre-built Nav2 map (`maps/campus_clean.yaml`):**
  - Bounds: `x ∈ [-180, 180] m`, `y ∈ [-170, 260] m` (`1440 × 1720` cells at `0.25 m/px`).
  - Enhanced from `ait_campus.pgm` using a `3×3` (`1 px = 0.25 m`) obstacle dilation so thin `1 px` walls and tree trunks remain solid in `NavfnPlanner`.

### 4.2 EV Charging Stations (`models/ev_charging_station`)
Each station includes a collision-free `1.8 × 1.6 m` floor bay with a glowing induction coil ring (allowing smooth drive-on parking), a `1.4 m` charger kiosk (`kiosk_body` + cyan display), canopy pillars outside the drive lane, and a `1.72 m` overhead solar canopy.

| Dock ID | Label | Dock Pose `(x, y, yaw)` | Bay Entrance (`pre_dock`) | Assigned Home Bot |
|---|---|---|---|---|
| `dock_1` | EV Dock 1 · SW Gate | `(-18.0, -95.0, -1.5708)` | `(-18.0, -85.0)` | `bot_1` (Blue) |
| `dock_2` | EV Dock 2 · SE Gate | `(18.0, -95.0, -1.5708)` | `(18.0, -85.0)` | `bot_2` (Green) |
| `dock_3` | EV Dock 3 · Central West | `(-42.0, -55.0, 1.5708)` | `(-42.0, -63.0)` | `bot_3` (Amber) |

### 4.3 Traffic Sign Boards & ArUco Checkpoints in `world_fleet.sdf`
- **YOLOv8 Sign Boards** (`0.80 × 0.56 m` panel centered at `z = 0.65 m`):
  - `sign_stop_avenue` (`(4.2, -77.0)`), `sign_goal_admin` (`(2.8, -59.5)`), `sign_left_plaza_sw` (`(-12.0, -59.5)`), `sign_right_plaza_se` (`(16.0, -59.5)`), `sign_forward_east` (`(46.8, -25.0)`).
- **ArUco Checkpoints (`DICT_4X4_50`)** (`0.44 × 0.44 m` panel on `0.52 × 0.52 m` emissive white border at `z = 0.48 m`):
  - `aruco_gate_24` (`(-4.6, -76.0)`), `aruco_dock1_25` (`(-16.0, -91.5)`), `aruco_dock2_26` (`(16.0, -91.5)`), `aruco_dock3_27` (`(-42.0, -66.0)`).

---

## 5. Robot Kinematics, Sensors & Localization

### 5.1 Zero-Scrub Centered Differential Drive (`urdf/robot_core.xacro`)
Standard 4-wheel fixed-axle skid-steer models scrub laterally during 90° turns in Gazebo's DART physics engine, causing wheel lockup and huge odometry drift. To preserve the 4WD CAD aesthetic while guaranteeing crisp turning:
- **Driven wheels (`drive_left`, `drive_right`):** Centered at `x = 0.0, y = ±0.11371 m` (`wheel_separation = 0.22742 m`, `wheel_radius = 0.065 m`, `mu1 = mu2 = 1.0`).
- **4 CAD wheels (`TR_LF`, `TR_LR`, `TR_RF`, `TR_RR`):** Rendered with original STL meshes at `x = ±0.13 m` and backed by `0.0645 m` low-friction spherical casters (`mu1 = mu2 = 0.005`) for zero-scrub chassis support.

### 5.2 Exact World-Space Localization (`urdf/gazebo_control.xacro`)
- `gz-sim-diff-drive-system` executes `/<ns>/cmd_vel` commands physically with `max_wheel_torque = 50 Nm` and `max_linear_acceleration = 2.0 m/s²` (`publish_odom = false`).
- `gz-sim-odometry-publisher-system` publishes true 2D pose directly in the `map` frame (`map → <ns>/base_link` TF + `/<ns>/odom` @ 50 Hz), eliminating yaw drift across multi-turn routes.

### 5.3 Sensor Suite (`urdf/lidar.xacro`, `urdf/sensors.xacro`)
- **360° GPU LiDAR:** Mounted on a raised mast at `z = 0.42 m` above `base_link` (`~0.46 m` above ground) to cleanly clear `0.22 m` visual-only campus road kerbs (`360` samples, `0.22–30.0 m` range, `10 Hz`, `gz_frame_id = <ns>/LIDAR`).
- **RGB Camera:** `640×480` (`R8G8B8`) @ `15 Hz`, `1.8 rad` horizontal FOV, `0.05–25.0 m` clip, `gz_frame_id = <ns>/CAM`.
- **IMU:** `50 Hz` with Gaussian noise (`angular_velocity stddev = 2e-4 rad/s`, `linear_acceleration stddev = 1.7e-2 m/s²`).

---

## 6. Pre-Built Campus Map & Structured Road Graph

All campus landmarks, charging docks, and obstacle-free road segments are stored in [campus_map.json](file:///home/utkarsh/ait_ws/AIT_Gazebo_SDF/ros2_ws/src/campus_fleet_sim/config/campus_map.json) and verified to have clear corridor width (`≥ 0.85–1.0 m` half-width on `campus_clean.pgm`):

### Selectable Destination Buildings

| Destination ID | Display Name | Map Coordinates `(x, y, yaw)` |
|---|---|---|
| `Admin_Block_Front` | Main Admin Building | `(2.8, -63.0, 1.5708)` |
| `Main_Gate` | Main Gate & Security | `(0.0, -108.0, -1.5708)` |
| `Sports_Complex_Plaza` | Sports & Athletics Complex | `(-34.0, -63.0, 3.1416)` |
| `Academic_East_Plaza` | Auditorium & Academic Wing | `(32.0, -63.0, 0.0)` |
| `Workshop_Road_East` | EV & Mechanical Workshop | `(54.0, -14.0, 0.5)` |
| `SW_EV_Parking` | SW EV Parking Plaza | `(-32.0, -85.0, 3.1416)` |
| `SE_EV_Parking` | SE EV Parking Plaza | `(32.0, -85.0, 0.0)` |

### Traffic-Separated Avenue Lanes
- **East-West Crossing (`y = -85.0`):** Clears the south avenue lamppost row (`y = -89`) and north tree row (`y = -81`).
- **Outbound Northbound Lane (`x = +2.8`):** `Avenue_South_Entry (2.8, -85.0)` → `Admin_Block_Front (2.8, -63.0)`.
- **Return Southbound Lane (`x = -2.8`):** `Admin_Plaza_West (-2.8, -63.0)` → `Avenue_Return_Entry (-2.8, -85.0)`.

---

## 7. Mission, EV Battery & Smart Charging State Machine

Managed by [fleet_charging_manager.py](file:///home/utkarsh/ait_ws/AIT_Gazebo_SDF/ros2_ws/src/campus_fleet_sim/scripts/fleet_charging_manager.py):

### 7.1 State Lifecycle
```text
DOCKED_IDLE (100% SoC, 0 A)
   │  [User dispatches destination]
   ▼
UNDOCKING ──(reverse -0.60 m/s until 8.5 m clear / at pre_dock)──▶ NAVIGATING (Dijkstra + Nav2 hops)
   ▲                                                                    │
   │                                            [Reached final dest]     │ [Low SoC ≤ 20% or
   │                                                    ▼               │  Thermal ≥ 58.5°C]
CHARGING ◀──(ONLY if dist_to_dock ≤ 0.45 m)── DOCKING ◀── ARRIVED (3 s) ┴──▶ RETURNING_TO_DOCK
(6%/s, +18.5A)                                                                (Smart dock pick)
```

### 7.2 Accurate EV Battery Management System (BMS)
- **Docked Standby (`DOCKED_IDLE`):** `0.0 A` draw, `0.0%` drain, pack cools toward `28.0 °C`.
- **Active Mission (`UNDOCKING`, `NAVIGATING`, `ARRIVED`, `RETURNING_TO_DOCK`, `DOCKING`):**
  - `drain = step_dist * 0.40 (% / m) + 0.04 (% / s) * dt`
  - `current = -(1.8 + 7.2 * min(1.5, |vx|)) A`
  - `voltage = 21.6 + 4.6 * (SoC / 100) - 0.15 (under drive load)`
- **Smart Charging & Strict Dock Guard:**
  - `CHARGING` engages **only** when `hypot(x - dock_x, y - dock_y) <= 0.45 m` (never on road timeouts; if alignment misses, the bot re-routes cleanly via `pre_dock`).
  - When a home dock is occupied, `_recommend_dock()` scores all docks by `drive_distance / 1.05 + estimated_wait_time` and reserves the lowest-cost dock.

---

## 8. AI Vision Pipeline & Live Web Command Center

### 8.1 Vision & LiDAR Monitor (`fleet_vision_monitor.py`)
- **ArUco Checkpoints:** Detects `DICT_4X4_50` IDs `{24, 25, 26, 27}` across all 3 cameras and logs the first discovering robot + campus zone.
- **YOLOv8 Traffic Signs:** Runs `weights/best.pt` (`imgsz = 320`, `conf = 0.38`, bounding-box aspect ratio filter `[0.45, 2.2]`) for `FORWARD`, `STOP`, `LEFT`, `RIGHT`, `ROTATE`, and `GOAL`.
- **Live Sensor Streams:** Stamps HUD overlays and bounding boxes onto `480×360` JPEGs (`/fleet/cam/{ns}`) and downsamples 72 LiDAR points (`/fleet/lidar/{ns}`).

### 8.2 Web Command Center (`fleet_dashboard.py` — `http://localhost:8088`)
- **Pre-Built Campus Map Canvas:** Renders `campus_clean.pgm`, building labels, road network, selected bot's planned Dijkstra route (cyan dashed), movement trails, EV dock statuses (`OCCUPIED`, `FREE`, `RESERVED`, `CHARGING`), and live LiDAR hits (green).
- **Mission Control Panel:** Per-bot destination selector (`Start`, `Dock`, `Stop`) + live judge demo fault drills (`Inject Low Battery`, `Inject Thermal Alert`, `Reset All Batteries`).
- **Live Bot Sensor Inspector:** Bot tabs (`Bot 1`, `Bot 2`, `Bot 3`) displaying the live annotated camera stream and a `360°` polar LiDAR radar (`16 m` range rings + minimum obstacle distance).

---

## 9. ROS 2 Topics, Actions & Command API

### Per-Robot ROS 2 Interfaces (`ns ∈ {bot_1, bot_2, bot_3}`)

| Topic / Action | Type | Direction | Description |
|---|---|---|---|
| `/{ns}/cmd_vel` | `geometry_msgs/msg/Twist` | ROS → GZ | Velocity command to `DiffDrive` |
| `/{ns}/odom` | `nav_msgs/msg/Odometry` | GZ → ROS | World-space pose in `map` frame (`50 Hz`) |
| `/{ns}/scan` | `sensor_msgs/msg/LaserScan` | GZ → ROS | 360° GPU LiDAR scan (`10 Hz`) |
| `/{ns}/camera/image_raw` | `sensor_msgs/msg/Image` | GZ → ROS | `640×480` RGB camera (`15 Hz`) |
| `/{ns}/imu` | `sensor_msgs/msg/Imu` | GZ → ROS | `50 Hz` IMU telemetry |
| `/{ns}/battery_state` | `sensor_msgs/msg/BatteryState` | Manager → ROS | Simulated EV BMS (`5 Hz`) |
| `/{ns}/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 Action | Hop-by-hop autonomous navigation server |

### Fleet & Dashboard Topics / HTTP Endpoints
- **ROS Topics:** `/clock`, `/tf`, `/tf_static`, `/map`, `/fleet/telemetry`, `/fleet/vision_events`, `/fleet/command`, `/fleet/cam/{ns}`, `/fleet/lidar/{ns}`.
- **HTTP Endpoints (`localhost:8088`):**
  - `GET /` — Web Command Center UI
  - `GET /map.png` — Pre-built campus occupancy map image
  - `GET /api/state` — Combined JSON (`telemetry`, `vision`, `lidars`)
  - `GET /api/camera?bot=bot_1` — Live annotated JPEG frame
  - `POST /api/command` — JSON command payload:
    - `{"cmd": "start_mission", "bot": "bot_1", "destination": "Admin_Block_Front"}`
    - `{"cmd": "return_to_dock", "bot": "bot_1"}`
    - `{"cmd": "stop_bot", "bot": "bot_1"}`
    - `{"cmd": "force_low_battery", "bot": "bot_1"}`
    - `{"cmd": "thermal_anomaly", "bot": "bot_1"}`
    - `{"cmd": "reset_batteries"}`

---

## 10. Build, Launch & Verification

### 10.1 Build Workspace
```bash
cd /home/utkarsh/ait_ws/AIT_Gazebo_SDF/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

### 10.2 Run With Gazebo GUI + Web Dashboard
```bash
cd /home/utkarsh/ait_ws/AIT_Gazebo_SDF
./launch_fleet.sh
```
Open **`http://localhost:8088`** in your browser. Under **Mission Control**, choose a destination for `EV-Bot 1` (e.g., *Main Admin Building*) and click **Start**.

### 10.3 Run Headless (For Testing or Low-GPU Systems)
```bash
cd /home/utkarsh/ait_ws/AIT_Gazebo_SDF
./launch_fleet.sh --headless
```

### 10.4 CLI Dispatch & Verification Snippets
```bash
# Dispatch bot_1 to Main Admin Building via HTTP API
curl -X POST http://localhost:8088/api/command \
  -H "Content-Type: application/json" \
  -d '{"cmd":"start_mission","bot":"bot_1","destination":"Admin_Block_Front"}'

# Inspect live robot & dock states
curl -s http://localhost:8088/api/state | python3 -m json.tool | head -n 45
```

---

## 11. Verified End-to-End Benchmark Results

Observed in a `150 s` full headless integration run dispatching `bot_1 → Admin_Block_Front` while `bot_2` and `bot_3` remained idle at their charging docks:

| Elapsed Time | `bot_1` State | Position `(x, y)` | SoC (%) | Distance (`m`) | Observed Events |
|---|---|---|---|---|---|
| `T = 16 s` | `DOCKED_IDLE` | `(-18.00, -95.00)` | `100.0%` | `0.0` | All 3 bots stationary at docks; LiDAR hits `29 / 28 / 52` |
| `T = 26 s` | `UNDOCKING` | `(-18.00, -89.28)` | `97.3%` | `5.7` | Verified **ArUco #25**; `bot_2`/`bot_3` remain `DOCKED_IDLE` |
| `T = 46 s` | `NAVIGATING` | `(-3.64, -85.30)` | `89.4%` | `23.4` | Crossing `y = -85` corridor; YOLO `GOAL (0.48)` |
| `T = 66 s` | `NAVIGATING` | `(2.57, -68.76)` | `79.8%` | `45.6` | Northbound lane (`yaw = 1.58`); YOLO **`STOP (0.87)`** |
| `T = 76 s` | `RETURNING_TO_DOCK` | `(1.09, -63.02)` | `76.6%` | `52.4` | Arrived at Main Admin Building; reserved `dock_1` |
| `T = 86 s` | `RETURNING_TO_DOCK` | `(-2.79, -69.47)` | `72.3%` | `62.3` | Southbound lane; verified **ArUco #24** |
| `T = 116 s` | `DOCKING` | `(-17.41, -85.68)` | `58.9%` | `92.6` | Reached `dock_1` bay entrance; precision alignment active |
| `T = 136 s` | `CHARGING` | `(-17.97, -94.57)` | `64.2%` | `101.5` | Docked (`dist = 0.44 m`); Gazebo true pose matched odom to **2 mm** |

---

## 12. Troubleshooting

- **Gazebo fails to start or disk-full error:** Verify free space (`df -h /`). Gazebo + Nav2 + logs need several hundred MB free; clear `~/.cache/yarn`, `~/.cache/Cypress`, `~/.ros/log/*`, or old snap revisions if near 100%.
- **Bot reports `Nav2 stack still initializing`:** Wait ~10–15 s after `./launch_fleet.sh` starts so `lifecycle_manager_navigation` finishes activating all 3 Nav2 stacks before clicking **Start**.
- **Dashboard camera image blank initially:** Give `fleet_vision_monitor.py` ~3–5 s after Gazebo starts to load `best.pt` and receive the first `/bot_i/camera/image_raw` frames.
- **No GPU available for YOLOv8:** `fleet_vision_monitor.py` automatically falls back to `device="cpu"` if `torch.cuda.is_available()` is false.
