#!/usr/bin/env python3
import heapq
import json
import math
import os
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String


def yaw_to_quat(yaw: float):
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))


def wrap_angle(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class ChargingDock:
    dock_id: str
    label: str
    dock_x: float
    dock_y: float
    dock_yaw: float
    pre_node: str
    pre_x: float
    pre_y: float
    status: str = "OCCUPIED"  # FREE, RESERVED, OCCUPIED, CHARGING
    occupant: Optional[str] = None
    queue: List[str] = field(default_factory=list)


@dataclass
class RobotState:
    ns: str
    label: str
    color_hex: str
    home_dock: str
    spawn_x: float
    spawn_y: float
    spawn_yaw: float
    x: float
    y: float
    yaw: float
    prev_bat_x: float = 0.0
    prev_bat_y: float = 0.0
    vx: float = 0.0
    wz: float = 0.0
    soc: float = 100.0
    voltage: float = 26.2
    current: float = 0.0
    temp_c: float = 28.0
    soh: float = 99.0
    dist_traveled_m: float = 0.0
    state: str = "DOCKED_IDLE"
    # DOCKED_IDLE, UNDOCKING, NAVIGATING, ARRIVED, RETURNING_TO_DOCK, DOCKING, CHARGING
    thermal_alert: bool = False
    mission_dest: str = ""
    mission_seq: int = 0
    target_name: str = ""
    target_x: float = 0.0
    target_y: float = 0.0
    assigned_dock: Optional[str] = None
    route_queue: List[str] = field(default_factory=list)
    planned_coords: List[List[float]] = field(default_factory=list)
    nav_goal_handle: Optional[object] = None
    nav_active: bool = False
    nav_ready: bool = False
    goal_seq: int = 0
    state_enter_t: float = 0.0
    last_goal_sent_t: float = 0.0
    nav_cmd_v: float = 0.0
    nav_cmd_w: float = 0.0
    nav_cmd_t: float = 0.0
    yielding_to: str = ""
    last_yield_log_t: float = 0.0
    trail: List[List[float]] = field(default_factory=list)
    last_trail_x: float = 0.0
    last_trail_y: float = 0.0


class FleetChargingManager(Node):
    def __init__(self):
        super().__init__("fleet_charging_manager")

        self.declare_parameter("low_soc_threshold", 20.0)
        self.declare_parameter("full_soc_threshold", 100.0)
        self.declare_parameter("charge_rate_pct_per_s", 6.0)
        self.declare_parameter("drain_pct_per_meter", 0.40)
        self.declare_parameter("avionics_drain_pct_per_s", 0.04)

        self.low_soc = float(self.get_parameter("low_soc_threshold").value)
        self.full_soc = float(self.get_parameter("full_soc_threshold").value)
        self.charge_rate = float(self.get_parameter("charge_rate_pct_per_s").value)
        self.drain_per_m = float(self.get_parameter("drain_pct_per_meter").value)
        self.avionics_drain = float(self.get_parameter("avionics_drain_pct_per_s").value)

        pkg_share = get_package_share_directory("campus_fleet_sim")
        with open(os.path.join(pkg_share, "config", "campus_map.json"), "r") as f:
            self.campus_cfg = json.load(f)

        self.nodes: Dict[str, List[float]] = self.campus_cfg["nodes"]
        self.destinations = {d["id"]: d for d in self.campus_cfg["destinations"]}
        self.adj: Dict[str, List[Tuple[str, float]]] = {k: [] for k in self.nodes}
        for u, v in self.campus_cfg["edges"]:
            base_w = math.hypot(self.nodes[u][0] - self.nodes[v][0], self.nodes[u][1] - self.nodes[v][1])
            # Prefer divided right-hand central avenue traffic to minimize head-on crossings:
            # East lane (Avenue_South_Entry -> Admin_Block_Front) prefers northbound (+Y)
            # West lane (Admin_Plaza_West -> Avenue_Return_Entry) prefers southbound (-Y)
            w_uv = base_w
            w_vu = base_w
            if u == "Avenue_South_Entry" and v == "Admin_Block_Front":
                w_vu = base_w * 1.65
            elif u == "Avenue_Return_Entry" and v == "Admin_Plaza_West":
                w_uv = base_w * 1.65
            self.adj[u].append((v, w_uv))
            self.adj[v].append((u, w_vu))

        self.docks: Dict[str, ChargingDock] = {}
        for did, dcfg in self.campus_cfg["docks"].items():
            dx, dy, dyaw = dcfg["dock_pose"]
            px, py, _ = dcfg["pre_dock_pose"]
            self.docks[did] = ChargingDock(
                dock_id=did,
                label=dcfg["label"],
                dock_x=dx,
                dock_y=dy,
                dock_yaw=dyaw,
                pre_node=dcfg["pre_dock_node"],
                pre_x=px,
                pre_y=py,
                status="OCCUPIED",
            )

        self.robots: Dict[str, RobotState] = {}
        specs = [
            ("bot_1", "EV-Bot 1 (Blue)", "#2563EB", "dock_1", 99.2),
            ("bot_2", "EV-Bot 2 (Green)", "#16A34A", "dock_2", 98.4),
            ("bot_3", "EV-Bot 3 (Amber)", "#EA580C", "dock_3", 98.9),
        ]
        for ns, label, color, home_id, soh in specs:
            d = self.docks[home_id]
            d.occupant = ns
            rb = RobotState(
                ns=ns,
                label=label,
                color_hex=color,
                home_dock=home_id,
                spawn_x=d.dock_x,
                spawn_y=d.dock_y,
                spawn_yaw=d.dock_yaw,
                x=d.dock_x,
                y=d.dock_y,
                yaw=d.dock_yaw,
                prev_bat_x=d.dock_x,
                prev_bat_y=d.dock_y,
                soh=soh,
                assigned_dock=home_id,
                target_name=f"{d.label} (Ready)",
                target_x=d.dock_x,
                target_y=d.dock_y,
                last_trail_x=d.dock_x,
                last_trail_y=d.dock_y,
                trail=[[round(d.dock_x, 2), round(d.dock_y, 2)]],
            )
            self.robots[ns] = rb

        self.mission_counter: int = 0
        self.pending_queue: List[dict] = []
        self.building_requests: Dict[str, dict] = {
            did: {
                "id": did,
                "label": dcfg["label"],
                "status": "IDLE",
                "assigned_bot": None,
                "est_dist_m": None,
                "queue_pos": None,
                "requested_ts": "",
            }
            for did, dcfg in self.destinations.items()
        }

        self.nav_clients: Dict[str, ActionClient] = {}
        self.cmd_pubs = {}
        self.bat_pubs = {}
        self.alerts: List[dict] = []

        for ns in self.robots:
            self.create_subscription(
                Odometry,
                f"/{ns}/odom",
                lambda msg, bot_ns=ns: self._odom_cb(bot_ns, msg),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                Twist,
                f"/{ns}/cmd_vel_nav",
                lambda msg, bot_ns=ns: self._nav_vel_cb(bot_ns, msg),
                10,
            )
            self.cmd_pubs[ns] = self.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
            self.bat_pubs[ns] = self.create_publisher(BatteryState, f"/{ns}/battery_state", 10)
            self.nav_clients[ns] = ActionClient(self, NavigateToPose, f"/{ns}/navigate_to_pose")

        self.telemetry_pub = self.create_publisher(String, "/fleet/telemetry", 10)
        self.create_subscription(String, "/fleet/command", self._command_cb, 10)

        self.last_tick_t = time.monotonic()
        self.create_timer(0.05, self._safety_vel_tick)   # 20 Hz collision & motion coordination gate
        self.create_timer(0.20, self._control_tick)      # 5 Hz BMS, FSM & building queue scheduler
        self.create_timer(0.35, self._publish_telemetry) # ~3 Hz live Digital Twin state
        self._push_alert(
            "COORDINATOR",
            "Multi-fleet coordinator online. Select any campus building to auto-assign closest free EV bot.",
            "INFO",
        )
        self.get_logger().info("FleetChargingManager ready (Building-request auto-allocator + collision guard).")

    def _push_alert(self, source: str, message: str, level: str = "INFO"):
        self.alerts.insert(0, {
            "ts": time.strftime("%H:%M:%S"),
            "source": source,
            "level": level,
            "message": message,
        })
        self.alerts = self.alerts[:25]

    def _nearest_node(self, x: float, y: float) -> str:
        return min(
            self.nodes.keys(),
            key=lambda k: math.hypot(self.nodes[k][0] - x, self.nodes[k][1] - y),
        )

    def _shortest_path_with_cost(self, start_node: str, end_node: str) -> Tuple[List[str], float]:
        if start_node == end_node:
            return [end_node], 0.0
        dist = {start_node: 0.0}
        prev = {}
        pq = [(0.0, start_node)]
        while pq:
            d, u = heapq.heappop(pq)
            if u == end_node:
                break
            if d > dist.get(u, float("inf")):
                continue
            for v, w in self.adj[u]:
                nd = d + w
                if nd < dist.get(v, float("inf")):
                    dist[v] = nd
                    prev[v] = u
                    heapq.heappush(pq, (nd, v))
        if end_node not in prev and start_node != end_node:
            return [end_node], float("inf")
        path = []
        cur = end_node
        while cur != start_node:
            path.append(cur)
            cur = prev[cur]
        path.append(start_node)
        path.reverse()
        real_len = 0.0
        for a, b in zip(path[:-1], path[1:]):
            real_len += math.hypot(self.nodes[a][0] - self.nodes[b][0], self.nodes[a][1] - self.nodes[b][1])
        return path, real_len

    def _shortest_path(self, start_node: str, end_node: str) -> List[str]:
        path, _ = self._shortest_path_with_cost(start_node, end_node)
        return path

    def _odom_cb(self, ns: str, msg: Odometry):
        rb = self.robots[ns]
        rb.x = msg.pose.pose.position.x
        rb.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        rb.yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        rb.vx = msg.twist.twist.linear.x
        rb.wz = msg.twist.twist.angular.z

        if math.hypot(rb.x - rb.last_trail_x, rb.y - rb.last_trail_y) >= 0.8:
            rb.last_trail_x = rb.x
            rb.last_trail_y = rb.y
            rb.trail.append([round(rb.x, 2), round(rb.y, 2)])
            if len(rb.trail) > 160:
                rb.trail.pop(0)

    def _nav_vel_cb(self, ns: str, msg: Twist):
        rb = self.robots[ns]
        rb.nav_cmd_v = float(msg.linear.x)
        rb.nav_cmd_w = float(msg.angular.z)
        rb.nav_cmd_t = time.monotonic()

    def _command_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        cmd = data.get("cmd")
        bot = data.get("bot")
        dest = data.get("destination")

        if cmd == "request_building" and dest in self.destinations:
            self._handle_building_request(dest)
        elif cmd == "dispatch_demo_wave":
            wave = data.get("destinations") or [
                "Sports_Complex_Plaza",
                "Academic_East_Plaza",
                "Workshop_Road_East",
            ]
            for d in wave:
                if d in self.destinations:
                    self._handle_building_request(d)
        elif cmd == "start_mission" and bot in self.robots and dest in self.destinations:
            self._start_mission(self.robots[bot], dest)
        elif cmd == "return_to_dock" and bot in self.robots:
            self._initiate_return_to_dock(self.robots[bot], reason="Manual return to dock")
        elif cmd == "stop_bot" and bot in self.robots:
            rb = self.robots[bot]
            self._cancel_nav(rb)
            self._publish_vel(rb, 0.0, 0.0)
            rb.route_queue = []
            rb.planned_coords = []
            if rb.state not in ("DOCKED_IDLE", "CHARGING"):
                rb.state = "ARRIVED"
                rb.state_enter_t = time.monotonic()
            self._push_alert(bot, "Mission paused/stopped by operator.", "WARN")
        elif cmd == "force_low_battery" and bot in self.robots:
            rb = self.robots[bot]
            rb.soc = 18.0
            self._push_alert(bot, f"Low-battery test injected (SoC={rb.soc:.0f}%).", "WARN")
            if rb.state in ("NAVIGATING", "ARRIVED", "UNDOCKING"):
                self._initiate_return_to_dock(rb, reason="Low battery (<20%)")
        elif cmd == "thermal_anomaly" and bot in self.robots:
            rb = self.robots[bot]
            rb.thermal_alert = True
            rb.temp_c = 58.5
            self._push_alert(bot, "Thermal anomaly (58.5°C)! Emergency return to dock.", "ERROR")
            if rb.state in ("NAVIGATING", "ARRIVED", "UNDOCKING"):
                self._initiate_return_to_dock(rb, reason="Thermal protection")
        elif cmd == "reset_batteries":
            for ns, rb in self.robots.items():
                rb.soc = 100.0
                rb.temp_c = 28.0
                rb.thermal_alert = False
                rb.dist_traveled_m = 0.0
            self.pending_queue.clear()
            for did, breq in self.building_requests.items():
                if breq["status"] == "QUEUED":
                    breq["status"] = "IDLE"
                    breq["queue_pos"] = None
            self._push_alert("SYSTEM", "All EV battery packs, thermal alerts & pending queue reset.", "INFO")

    def _estimate_route_distance(self, rb: RobotState, dest_id: str) -> float:
        in_dock = self._inside_any_dock(rb)
        if in_dock:
            start_node = self.docks[in_dock].pre_node
            _, graph_len = self._shortest_path_with_cost(start_node, dest_id)
            return math.hypot(rb.x - self.docks[in_dock].pre_x, rb.y - self.docks[in_dock].pre_y) + graph_len
        start_node = self._nearest_node(rb.x, rb.y)
        _, graph_len = self._shortest_path_with_cost(start_node, dest_id)
        approach = math.hypot(rb.x - self.nodes[start_node][0], rb.y - self.nodes[start_node][1])
        return approach + graph_len

    def _select_closest_free_bot(self, dest_id: str) -> Optional[Tuple[RobotState, float]]:
        candidates = []
        for rb in self.robots.values():
            if not rb.nav_ready or rb.thermal_alert:
                continue
            if rb.state in ("DOCKED_IDLE", "ARRIVED") and rb.soc >= 25.0:
                tier = 0
            elif rb.state == "CHARGING" and rb.soc >= 65.0:
                tier = 1
            else:
                continue
            dist_m = self._estimate_route_distance(rb, dest_id)
            # Small bonus for higher SoC cleanly breaks equal-distance ties
            score = dist_m - 0.02 * rb.soc
            candidates.append((tier, score, rb.ns, dist_m, rb))
        if not candidates:
            return None
        candidates.sort(key=lambda item: (item[0], item[1], item[2]))
        _, _, _, best_dist, best_rb = candidates[0]
        return best_rb, best_dist

    def _handle_building_request(self, dest_id: str):
        dest_lbl = self.destinations[dest_id]["label"]
        cur = self.building_requests.get(dest_id, {})
        if cur.get("status") in ("DISPATCHED", "SERVING", "QUEUED"):
            self._push_alert(
                "COORDINATOR",
                f"{dest_lbl} already has an active/queued EV request ({cur.get('status')}).",
                "WARN",
            )
            return

        selected = self._select_closest_free_bot(dest_id)
        ts_now = time.strftime("%H:%M:%S")
        if selected is not None:
            rb, est_dist = selected
            self.building_requests[dest_id].update({
                "status": "DISPATCHED",
                "assigned_bot": rb.ns,
                "est_dist_m": round(est_dist, 1),
                "queue_pos": None,
                "requested_ts": ts_now,
            })
            self._start_mission(rb, dest_id, allocator_note=f"closest free ({est_dist:.1f} m, {rb.soc:.0f}% SoC)")
        else:
            if not any(q["destination"] == dest_id for q in self.pending_queue):
                self.pending_queue.append({"destination": dest_id, "requested_ts": ts_now})
            qpos = len(self.pending_queue)
            self.building_requests[dest_id].update({
                "status": "QUEUED",
                "assigned_bot": None,
                "est_dist_m": None,
                "queue_pos": qpos,
                "requested_ts": ts_now,
            })
            self._push_alert(
                "COORDINATOR",
                f"Building request [{dest_lbl}] queued (#{qpos}) — waiting for closest free EV bot.",
                "INFO",
            )

    def _process_pending_requests(self):
        if not self.pending_queue:
            return
        head = self.pending_queue[0]
        dest_id = head["destination"]
        selected = self._select_closest_free_bot(dest_id)
        if selected is None:
            return
        self.pending_queue.pop(0)
        rb, est_dist = selected
        self.building_requests[dest_id].update({
            "status": "DISPATCHED",
            "assigned_bot": rb.ns,
            "est_dist_m": round(est_dist, 1),
            "queue_pos": None,
            "requested_ts": head["requested_ts"],
        })
        for idx, q in enumerate(self.pending_queue, start=1):
            if q["destination"] in self.building_requests:
                self.building_requests[q["destination"]]["queue_pos"] = idx
        self._start_mission(rb, dest_id, allocator_note=f"dequeued -> closest free ({est_dist:.1f} m)")

    def _sync_building_statuses(self):
        active_by_dest: Dict[str, Tuple[str, str]] = {}
        for ns, rb in self.robots.items():
            if rb.mission_dest and rb.state in ("UNDOCKING", "NAVIGATING"):
                active_by_dest[rb.mission_dest] = ("DISPATCHED", ns)
            elif rb.mission_dest and rb.state == "ARRIVED":
                active_by_dest[rb.mission_dest] = ("SERVING", ns)
        queued_map = {q["destination"]: idx for idx, q in enumerate(self.pending_queue, start=1)}

        for did, breq in self.building_requests.items():
            if did in active_by_dest:
                st, bns = active_by_dest[did]
                breq["status"] = st
                breq["assigned_bot"] = bns
                breq["queue_pos"] = None
            elif did in queued_map:
                breq["status"] = "QUEUED"
                breq["assigned_bot"] = None
                breq["queue_pos"] = queued_map[did]
            else:
                breq["status"] = "IDLE"
                breq["assigned_bot"] = None
                breq["est_dist_m"] = None
                breq["queue_pos"] = None

    def _start_mission(self, rb: RobotState, dest_id: str, allocator_note: str = ""):
        if not self.nav_clients[rb.ns].server_is_ready():
            self._push_alert(rb.ns, "Nav2 stack still initializing, retrying via queue...", "WARN")
            return

        # Clear previous mission building badge if re-assigned mid-ARRIVED
        if rb.mission_dest and rb.mission_dest != dest_id and rb.mission_dest in self.building_requests:
            if self.building_requests[rb.mission_dest].get("assigned_bot") == rb.ns:
                self.building_requests[rb.mission_dest]["status"] = "IDLE"
                self.building_requests[rb.mission_dest]["assigned_bot"] = None

        self._cancel_nav(rb)
        self.mission_counter += 1
        rb.mission_seq = self.mission_counter
        rb.mission_dest = dest_id
        rb.trail = [[round(rb.x, 2), round(rb.y, 2)]]
        rb.last_trail_x, rb.last_trail_y = rb.x, rb.y
        rb.yielding_to = ""

        in_dock_id = self._inside_any_dock(rb)
        dest_lbl = self.destinations[dest_id]["label"]
        if in_dock_id:
            start_node = self.docks[in_dock_id].pre_node
            route = self._shortest_path(start_node, dest_id)
            rb.assigned_dock = in_dock_id
            rb.route_queue = route
            rb.planned_coords = [[round(rb.x, 2), round(rb.y, 2)]] + [self.nodes[n] for n in route]
            rb.state = "UNDOCKING"
            rb.state_enter_t = time.monotonic()
            rb.target_name = f"Undocking -> {dest_lbl}"
            rb.target_x, rb.target_y = self.nodes[start_node]
            why = f" [{allocator_note}]" if allocator_note else ""
            self._push_alert(
                "COORDINATOR",
                f"Request [{dest_lbl}] -> Assigned {rb.label}{why} ({len(route)} hops).",
                "INFO",
            )
        else:
            self._release_dock(rb)
            start_node = self._nearest_node(rb.x, rb.y)
            route = self._shortest_path(start_node, dest_id)
            rb.route_queue = route
            rb.planned_coords = [[round(rb.x, 2), round(rb.y, 2)]] + [self.nodes[n] for n in route]
            rb.state = "NAVIGATING"
            rb.state_enter_t = time.monotonic()
            self._send_next_hop(rb)
            self._push_alert("COORDINATOR", f"Re-assigned {rb.label} -> {dest_lbl}.", "INFO")

    def _inside_any_dock(self, rb: RobotState) -> Optional[str]:
        for did, d in self.docks.items():
            if math.hypot(rb.x - d.dock_x, rb.y - d.dock_y) <= 1.2:
                return did
        return None

    def _recommend_dock(self, rb: RobotState) -> ChargingDock:
        home = self.docks[rb.home_dock]
        if home.status == "FREE" or home.occupant == rb.ns:
            return home

        best_dock = home
        best_score = float("inf")
        for dock in self.docks.values():
            if dock.occupant == rb.ns:
                return dock
            dist = math.hypot(rb.x - dock.pre_x, rb.y - dock.pre_y)
            drive_eta = dist / 1.05
            wait_eta = 0.0
            if dock.status in ("OCCUPIED", "RESERVED"):
                wait_eta = 60.0
            elif dock.status == "CHARGING" and dock.occupant in self.robots:
                occ = self.robots[dock.occupant]
                wait_eta = max(4.0, (self.full_soc - occ.soc) / max(self.charge_rate, 0.5))
            score = drive_eta + wait_eta
            if score < best_score:
                best_score = score
                best_dock = dock
        return best_dock

    def _initiate_return_to_dock(self, rb: RobotState, reason: str):
        in_dock = self._inside_any_dock(rb)
        if in_dock and rb.state in ("DOCKED_IDLE", "CHARGING"):
            return

        self._cancel_nav(rb)
        dock = self._recommend_dock(rb)
        rb.assigned_dock = dock.dock_id
        if dock.status == "FREE":
            dock.status = "RESERVED"
            dock.occupant = rb.ns

        start_node = self._nearest_node(rb.x, rb.y)
        route = self._shortest_path(start_node, dock.pre_node)
        if len(route) > 1 and math.hypot(rb.x - self.nodes[route[0]][0], rb.y - self.nodes[route[0]][1]) < 1.5:
            route.pop(0)
        rb.route_queue = route
        rb.planned_coords = (
            [[round(rb.x, 2), round(rb.y, 2)]]
            + [self.nodes[n] for n in route]
            + [[dock.dock_x, dock.dock_y]]
        )
        rb.state = "RETURNING_TO_DOCK"
        rb.state_enter_t = time.monotonic()
        self._send_next_hop(rb)
        self._push_alert(rb.ns, f"{reason} -> Returning to {dock.label}.", "INFO")

    def _send_next_hop(self, rb: RobotState):
        if not rb.route_queue:
            return
        node_name = rb.route_queue[0]
        tx, ty = self.nodes[node_name]

        if len(rb.route_queue) > 1:
            nx, ny = self.nodes[rb.route_queue[1]]
            yaw = math.atan2(ny - ty, nx - tx)
        elif rb.state == "NAVIGATING" and rb.mission_dest in self.destinations:
            yaw = self.destinations[rb.mission_dest]["yaw"]
        elif rb.state == "RETURNING_TO_DOCK" and rb.assigned_dock:
            yaw = self.docks[rb.assigned_dock].dock_yaw
        else:
            yaw = math.atan2(ty - rb.y, tx - rb.x)

        rb.target_name = node_name
        rb.target_x, rb.target_y = tx, ty
        self._send_nav_goal(rb, tx, ty, yaw)

    def _send_nav_goal(self, rb: RobotState, x: float, y: float, yaw: float):
        client = self.nav_clients[rb.ns]
        if not client.server_is_ready():
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        qx, qy, qz, qw = yaw_to_quat(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        rb.goal_seq += 1
        seq = rb.goal_seq
        rb.nav_active = True
        rb.last_goal_sent_t = time.monotonic()
        fut = client.send_goal_async(goal)
        fut.add_done_callback(lambda f, bot=rb, gseq=seq: self._on_goal_response(bot, gseq, f))

    def _on_goal_response(self, rb: RobotState, seq: int, future):
        if seq != rb.goal_seq:
            return
        try:
            handle = future.result()
        except Exception:
            rb.nav_active = False
            return
        if not handle.accepted:
            rb.nav_active = False
            return
        rb.nav_goal_handle = handle
        res_fut = handle.get_result_async()
        res_fut.add_done_callback(lambda f, bot=rb, gseq=seq: self._on_nav_result(bot, gseq, f))

    def _on_nav_result(self, rb: RobotState, seq: int, future):
        if seq != rb.goal_seq:
            return
        rb.nav_active = False
        rb.nav_goal_handle = None
        try:
            status = future.result().status
        except Exception:
            status = GoalStatus.STATUS_ABORTED

        if status in (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_CANCELING):
            return

        if rb.state in ("NAVIGATING", "RETURNING_TO_DOCK"):
            if status == GoalStatus.STATUS_SUCCEEDED:
                self._advance_route_hop(rb)
            else:
                self._send_next_hop(rb)

    def _advance_route_hop(self, rb: RobotState):
        if rb.route_queue:
            rb.route_queue.pop(0)
        if rb.route_queue:
            self._send_next_hop(rb)
        else:
            self._cancel_nav(rb)
            self._publish_vel(rb, 0.0, 0.0)
            if rb.state == "NAVIGATING":
                rb.state = "ARRIVED"
                rb.state_enter_t = time.monotonic()
                dest_label = self.destinations.get(rb.mission_dest, {}).get("label", rb.mission_dest)
                rb.target_name = f"Arrived: {dest_label}"
                self._push_alert(rb.ns, f"Arrived at {dest_label}! Returning to EV dock shortly.", "INFO")
            elif rb.state == "RETURNING_TO_DOCK" and rb.assigned_dock:
                dock = self.docks[rb.assigned_dock]
                rb.state = "DOCKING"
                rb.state_enter_t = time.monotonic()
                rb.target_name = f"Aligning into {dock.label}"
                self._push_alert(rb.ns, f"Reached {dock.label} bay entrance. Docking...", "INFO")

    def _cancel_nav(self, rb: RobotState):
        rb.goal_seq += 1
        if rb.nav_goal_handle is not None:
            try:
                rb.nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
        rb.nav_active = False
        rb.nav_goal_handle = None
        rb.nav_cmd_v = 0.0
        rb.nav_cmd_w = 0.0

    def _release_dock(self, rb: RobotState):
        if rb.assigned_dock and rb.assigned_dock in self.docks:
            dock = self.docks[rb.assigned_dock]
            if dock.occupant == rb.ns:
                dock.occupant = None
                dock.status = "FREE"
        rb.assigned_dock = None

    def _publish_vel(self, rb: RobotState, v: float, w: float):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pubs[rb.ns].publish(msg)

    def _priority_key(self, rb: RobotState) -> Tuple[int, int, str]:
        rank_map = {
            "DOCKING": 4,
            "RETURNING_TO_DOCK": 3,
            "NAVIGATING": 2,
            "UNDOCKING": 1,
        }
        r = rank_map.get(rb.state, 0)
        # Higher rank first; tie-break by earlier mission_seq (smaller negative), then bot name
        return (r, -rb.mission_seq, -ord(rb.ns[-1]))

    def _apply_coordination_guard(self, rb: RobotState, v_des: float, w_des: float, now: float) -> Tuple[float, float]:
        rb.yielding_to = ""
        if rb.state in ("DOCKED_IDLE", "CHARGING", "ARRIVED"):
            return (0.0, 0.0)

        # Dock entrance guard so multiple bots never enter the same dock/pre-dock simultaneously
        if rb.state in ("UNDOCKING", "DOCKING") and rb.assigned_dock:
            dock = self.docks[rb.assigned_dock]
            for other in self.robots.values():
                if other.ns == rb.ns or other.state in ("DOCKED_IDLE", "CHARGING"):
                    continue
                if math.hypot(other.x - dock.pre_x, other.y - dock.pre_y) < 2.2:
                    if self._priority_key(other) > self._priority_key(rb) or math.hypot(rb.x - other.x, rb.y - other.y) < 1.8:
                        rb.yielding_to = other.ns
                        return (0.0, 0.0)

        if abs(v_des) < 0.01 and abs(w_des) < 0.02:
            return (0.0, 0.0)

        travel_yaw = rb.yaw if v_des >= 0.0 else wrap_angle(rb.yaw + math.pi)
        v_scale = 1.0
        w_bias = 0.0

        for other in self.robots.values():
            if other.ns == rb.ns:
                continue
            dx = other.x - rb.x
            dy = other.y - rb.y
            d = math.hypot(dx, dy)
            if d > 3.4:
                continue

            # Ignore parked bots inside their dock bay when rb is > 1.35 m away
            if other.state in ("DOCKED_IDLE", "CHARGING") and d > 1.35:
                continue

            bearing = math.atan2(dy, dx)
            rel_signed = wrap_angle(bearing - travel_yaw)
            rel = abs(rel_signed)
            other_active = other.state in ("UNDOCKING", "NAVIGATING", "RETURNING_TO_DOCK", "DOCKING")
            i_am_higher = (not other_active) or (self._priority_key(rb) > self._priority_key(other))

            # Ultra-close personal buffer (< 0.90 m): asymmetric resolution prevents mutual deadlock
            if (d < 0.90 and rel < 1.30) or d < 0.72:
                rb.yielding_to = other.ns
                if now - rb.last_yield_log_t > 5.0:
                    rb.last_yield_log_t = now
                    self._push_alert("COORDINATION", f"{rb.ns} safety shield near {other.ns} (d={d:.2f}m).", "WARN")
                if not i_am_higher:
                    # Lower-priority reverses + turns right away from centerline
                    return (-0.32, 0.75)
                return (0.0, 0.0)

            if rel < 1.00 and other_active:
                hd_diff = abs(wrap_angle(other.yaw - rb.yaw))
                if not i_am_higher:
                    if hd_diff > 1.75:
                        # Head-on encounter: lower priority pulls right onto shoulder instead of blocking centerline
                        rb.yielding_to = other.ns
                        if now - rb.last_yield_log_t > 5.0:
                            rb.last_yield_log_t = now
                            self._push_alert("COORDINATION", f"{rb.ns} pulling right for {other.ns} (d={d:.2f}m).", "INFO")
                        if d < 1.45 and rel < 0.55:
                            return (-0.28, 0.65)
                        elif rel < 0.60:
                            return (0.40, -0.95)
                        elif d < 2.20:
                            return (0.0, 0.0)
                    elif hd_diff >= 0.95 and d < 2.85:
                        # Crossing junction: lower priority holds before intersection
                        rb.yielding_to = other.ns
                        if now - rb.last_yield_log_t > 5.0:
                            rb.last_yield_log_t = now
                            self._push_alert("COORDINATION", f"{rb.ns} yielding crossing to {other.ns} (d={d:.2f}m).", "INFO")
                        return (0.0, 0.0)
                    else:
                        # Same direction convoy
                        factor = max(0.0, min(1.0, (d - 1.35) / 1.50))
                        if factor < v_scale:
                            v_scale = factor
                            rb.yielding_to = other.ns
                else:
                    # Higher-priority bot passes smoothly on open side while scaling gently if tight
                    if d < 3.10 and rel < 0.80 and hd_diff > 1.20:
                        if d < 2.20:
                            v_scale = min(v_scale, 0.72)
                        # Steer opposite to signed bearing (default keep-right if nearly centered)
                        w_bias += (-0.65 if rel_signed >= -0.08 else 0.65)

        return (v_des * v_scale, max(-1.5, min(1.5, w_des * (v_scale if v_scale < 0.25 else 1.0) + w_bias)))

    def _safety_vel_tick(self):
        now = time.monotonic()
        for ns, rb in self.robots.items():
            v_des, w_des = 0.0, 0.0

            if rb.state in ("DOCKED_IDLE", "ARRIVED", "CHARGING"):
                v_des, w_des = 0.0, 0.0
            elif rb.state == "UNDOCKING":
                v_des, w_des = -0.60, 0.0
            elif rb.state == "DOCKING":
                dock = self.docks.get(rb.assigned_dock)
                if dock:
                    dx = dock.dock_x - rb.x
                    dy = dock.dock_y - rb.y
                    dist = math.hypot(dx, dy)
                    if dist > 0.45 and dist <= 14.0:
                        desired_yaw = math.atan2(dy, dx)
                        err = wrap_angle(desired_yaw - rb.yaw)
                        v_des = 0.0 if abs(err) > 0.35 else min(0.50, max(0.18, 0.45 * dist))
                        w_des = max(-1.0, min(1.0, 2.0 * err))
            elif rb.state in ("NAVIGATING", "RETURNING_TO_DOCK"):
                if now - rb.nav_cmd_t <= 0.65:
                    v_des, w_des = rb.nav_cmd_v, rb.nav_cmd_w

            v_safe, w_safe = self._apply_coordination_guard(rb, v_des, w_des, now)
            self._publish_vel(rb, v_safe, w_safe)

    def _control_tick(self):
        now = time.monotonic()
        dt = max(0.02, min(0.5, now - self.last_tick_t))
        self.last_tick_t = now

        for ns, rb in self.robots.items():
            if not rb.nav_ready and self.nav_clients[ns].server_is_ready():
                rb.nav_ready = True

            # 1. Accurate distance-based Battery SoC update
            step_dist = math.hypot(rb.x - rb.prev_bat_x, rb.y - rb.prev_bat_y)
            rb.prev_bat_x, rb.prev_bat_y = rb.x, rb.y
            rb.dist_traveled_m += step_dist

            if rb.state == "DOCKED_IDLE":
                rb.current = 0.0
                target_temp = 58.0 if rb.thermal_alert else 28.0
                rb.temp_c += (target_temp - rb.temp_c) * 0.05
            elif rb.state == "CHARGING":
                dock = self.docks[rb.assigned_dock] if rb.assigned_dock else None
                if dock and math.hypot(rb.x - dock.dock_x, rb.y - dock.dock_y) <= 0.65:
                    rb.soc = min(self.full_soc, rb.soc + self.charge_rate * dt)
                    rb.current = 18.5
                    rb.temp_c += (33.5 - rb.temp_c) * 0.08
                else:
                    rb.state = "RETURNING_TO_DOCK"
            else:
                drain = step_dist * self.drain_per_m + self.avionics_drain * dt
                rb.soc = max(0.0, rb.soc - drain)
                rb.current = round(-(1.8 + 7.2 * min(1.5, abs(rb.vx))), 1)
                target_temp = 58.5 if rb.thermal_alert else (29.0 + 3.0 * min(1.5, abs(rb.vx)))
                rb.temp_c += (target_temp - rb.temp_c) * 0.05

            rb.voltage = round(
                21.6 + 4.6 * (rb.soc / 100.0) + (0.45 if rb.state == "CHARGING" else (-0.15 if abs(rb.vx) > 0.1 else 0.0)),
                2,
            )
            self._publish_battery_msg(rb)

            # 2. Emergency low-battery / thermal protection during active mission
            if rb.state == "NAVIGATING" and (rb.soc <= self.low_soc or rb.thermal_alert):
                self._initiate_return_to_dock(
                    rb, reason=f"Low battery ({rb.soc:.0f}%)" if rb.soc <= self.low_soc else "Thermal alert"
                )
                continue

            # 3. State machine transitions (motion commands handled at 20 Hz in _safety_vel_tick)
            if rb.state == "UNDOCKING":
                dock = self.docks[rb.assigned_dock] if rb.assigned_dock else None
                if dock is None:
                    rb.state = "NAVIGATING"
                    self._send_next_hop(rb)
                    continue
                dist_from_dock = math.hypot(rb.x - dock.dock_x, rb.y - dock.dock_y)
                dist_to_pre = math.hypot(rb.x - dock.pre_x, rb.y - dock.pre_y)
                if dist_from_dock >= 8.5 or dist_to_pre <= 1.2 or (now - rb.state_enter_t > 20.0):
                    self._release_dock(rb)
                    rb.state = "NAVIGATING"
                    rb.state_enter_t = now
                    self._send_next_hop(rb)

            elif rb.state in ("NAVIGATING", "RETURNING_TO_DOCK"):
                if rb.route_queue:
                    nx, ny = self.nodes[rb.route_queue[0]]
                    d_hop = math.hypot(rb.x - nx, rb.y - ny)
                    is_last = len(rb.route_queue) == 1
                    thresh = 0.75 if is_last else 1.35
                    if d_hop <= thresh:
                        self._advance_route_hop(rb)
                    elif not rb.nav_active and (now - rb.last_goal_sent_t > 3.0):
                        self._send_next_hop(rb)

            elif rb.state == "ARRIVED":
                if now - rb.state_enter_t >= 3.0:
                    self._initiate_return_to_dock(rb, reason="Task completed")

            elif rb.state == "DOCKING":
                dock = self.docks.get(rb.assigned_dock)
                if not dock:
                    rb.state = "DOCKED_IDLE"
                    continue
                dist = math.hypot(dock.dock_x - rb.x, dock.dock_y - rb.y)
                if dist <= 0.45:
                    dock.status = "CHARGING"
                    dock.occupant = rb.ns
                    rb.state = "CHARGING"
                    rb.thermal_alert = False
                    rb.planned_coords = []
                    rb.target_name = dock.label
                    rb.state_enter_t = now
                    self._push_alert(rb.ns, f"Docked at {dock.label} (dist={dist:.2f}m). Charging active!", "INFO")
                elif dist > 14.0 or (now - rb.state_enter_t > 38.0):
                    self._push_alert(rb.ns, f"Re-aligning approach to {dock.label}...", "WARN")
                    self._initiate_return_to_dock(rb, reason="Re-aligning dock approach")

            elif rb.state == "CHARGING":
                dock = self.docks.get(rb.assigned_dock)
                if rb.soc >= self.full_soc:
                    rb.soc = 100.0
                    rb.state = "DOCKED_IDLE"
                    rb.planned_coords = []
                    if dock:
                        dock.status = "OCCUPIED"
                        dock.occupant = rb.ns
                        rb.target_name = f"{dock.label} (Ready)"
                    self._push_alert(rb.ns, f"Charged to 100%. Standing by at {dock.label if dock else 'dock'}.", "INFO")

        self._process_pending_requests()
        self._sync_building_statuses()

    def _publish_battery_msg(self, rb: RobotState):
        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = float(rb.voltage)
        msg.current = float(rb.current)
        msg.percentage = float(rb.soc / 100.0)
        msg.temperature = float(rb.temp_c)
        msg.present = True
        msg.power_supply_status = (
            BatteryState.POWER_SUPPLY_STATUS_CHARGING
            if rb.state == "CHARGING"
            else (
                BatteryState.POWER_SUPPLY_STATUS_FULL
                if rb.state == "DOCKED_IDLE" and rb.soc >= 99.5
                else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
            )
        )
        msg.power_supply_health = (
            BatteryState.POWER_SUPPLY_HEALTH_OVERHEAT
            if rb.thermal_alert
            else BatteryState.POWER_SUPPLY_HEALTH_GOOD
        )
        self.bat_pubs[rb.ns].publish(msg)

    def _publish_telemetry(self):
        payload = {
            "timestamp": time.strftime("%H:%M:%S"),
            "buildings": self.campus_cfg["buildings"],
            "road_nodes": self.nodes,
            "road_edges": self.campus_cfg["edges"],
            "destinations": self.campus_cfg["destinations"],
            "building_requests": list(self.building_requests.values()),
            "pending_queue": self.pending_queue,
            "robots": {
                ns: {
                    "ns": ns,
                    "label": rb.label,
                    "color": rb.color_hex,
                    "x": round(rb.x, 2),
                    "y": round(rb.y, 2),
                    "yaw": round(rb.yaw, 2),
                    "speed": round(abs(rb.vx), 2),
                    "dist_m": round(rb.dist_traveled_m, 1),
                    "soc": round(rb.soc, 1),
                    "voltage": rb.voltage,
                    "current": round(rb.current, 1),
                    "temp_c": round(rb.temp_c, 1),
                    "soh": rb.soh,
                    "state": rb.state,
                    "yielding_to": rb.yielding_to,
                    "thermal_alert": rb.thermal_alert,
                    "mission_dest": rb.mission_dest,
                    "target_name": rb.target_name,
                    "target_x": round(rb.target_x, 2),
                    "target_y": round(rb.target_y, 2),
                    "assigned_dock": rb.assigned_dock,
                    "planned_coords": rb.planned_coords,
                    "trail": rb.trail,
                }
                for ns, rb in self.robots.items()
            },
            "docks": {
                did: {
                    "dock_id": did,
                    "label": d.label,
                    "x": d.dock_x,
                    "y": d.dock_y,
                    "status": d.status,
                    "occupant": d.occupant,
                }
                for did, d in self.docks.items()
            },
            "alerts": self.alerts,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.telemetry_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FleetChargingManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
