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
            w = math.hypot(self.nodes[u][0] - self.nodes[v][0], self.nodes[u][1] - self.nodes[v][1])
            self.adj[u].append((v, w))
            self.adj[v].append((u, w))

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
            ("bot_1", "EV-Bot 1 (Blue)", "#1E88E5", "dock_1", 99.2),
            ("bot_2", "EV-Bot 2 (Green)", "#2E7D32", "dock_2", 98.4),
            ("bot_3", "EV-Bot 3 (Amber)", "#FB8C00", "dock_3", 98.9),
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
                target_name=d.label,
                target_x=d.dock_x,
                target_y=d.dock_y,
                last_trail_x=d.dock_x,
                last_trail_y=d.dock_y,
                trail=[[round(d.dock_x, 2), round(d.dock_y, 2)]],
            )
            self.robots[ns] = rb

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
            self.cmd_pubs[ns] = self.create_publisher(Twist, f"/{ns}/cmd_vel", 10)
            self.bat_pubs[ns] = self.create_publisher(BatteryState, f"/{ns}/battery_state", 10)
            self.nav_clients[ns] = ActionClient(self, NavigateToPose, f"/{ns}/navigate_to_pose")

        self.telemetry_pub = self.create_publisher(String, "/fleet/telemetry", 10)
        self.create_subscription(String, "/fleet/command", self._command_cb, 10)

        self.last_tick_t = time.monotonic()
        self.create_timer(0.2, self._control_tick)
        self.create_timer(0.4, self._publish_telemetry)
        self._push_alert("SYSTEM", "Fleet ready. All 3 EV bots docked at charging stations. Select a destination to dispatch.", "INFO")
        self.get_logger().info("FleetChargingManager ready (docked-standby mode).")

    def _push_alert(self, source: str, message: str, level: str = "INFO"):
        self.alerts.insert(0, {
            "ts": time.strftime("%H:%M:%S"),
            "source": source,
            "level": level,
            "message": message,
        })
        self.alerts = self.alerts[:20]

    def _nearest_node(self, x: float, y: float) -> str:
        return min(
            self.nodes.keys(),
            key=lambda k: math.hypot(self.nodes[k][0] - x, self.nodes[k][1] - y),
        )

    def _shortest_path(self, start_node: str, end_node: str) -> List[str]:
        if start_node == end_node:
            return [end_node]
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
            return [end_node]
        path = []
        cur = end_node
        while cur != start_node:
            path.append(cur)
            cur = prev[cur]
        path.append(start_node)
        path.reverse()
        return path

    def _odom_cb(self, ns: str, msg: Odometry):
        rb = self.robots[ns]
        # OdometryPublisher reports exact world pose in map frame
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

    def _command_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        cmd = data.get("cmd")
        bot = data.get("bot")

        if cmd == "start_mission" and bot in self.robots:
            dest = data.get("destination")
            if dest in self.destinations:
                self._start_mission(self.robots[bot], dest)
        elif cmd == "return_to_dock" and bot in self.robots:
            self._initiate_return_to_dock(self.robots[bot], reason="Manual return to dock")
        elif cmd == "stop_bot" and bot in self.robots:
            rb = self.robots[bot]
            self._cancel_nav(rb)
            self._drive_cmd(rb, 0.0, 0.0)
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
            if rb.state in ("NAVIGATING", "ARRIVED"):
                self._initiate_return_to_dock(rb, reason="Low battery (<20%)")
        elif cmd == "thermal_anomaly" and bot in self.robots:
            rb = self.robots[bot]
            rb.thermal_alert = True
            rb.temp_c = 58.5
            self._push_alert(bot, "Thermal anomaly (58.5°C)! Emergency return to dock.", "ERROR")
            if rb.state in ("NAVIGATING", "ARRIVED"):
                self._initiate_return_to_dock(rb, reason="Thermal protection")
        elif cmd == "reset_batteries":
            for ns, rb in self.robots.items():
                rb.soc = 100.0
                rb.temp_c = 28.0
                rb.thermal_alert = False
                rb.dist_traveled_m = 0.0
            self._push_alert("SYSTEM", "All EV battery packs & alerts reset to 100%.", "INFO")

    def _start_mission(self, rb: RobotState, dest_id: str):
        if not self.nav_clients[rb.ns].server_is_ready():
            self._push_alert(rb.ns, "Nav2 stack still initializing, please retry in 2 seconds.", "WARN")
            return

        self._cancel_nav(rb)
        rb.mission_dest = dest_id
        rb.trail = [[round(rb.x, 2), round(rb.y, 2)]]
        rb.last_trail_x, rb.last_trail_y = rb.x, rb.y

        # Check if currently inside a dock
        in_dock_id = self._inside_any_dock(rb)
        if in_dock_id:
            start_node = self.docks[in_dock_id].pre_node
            route = self._shortest_path(start_node, dest_id)
            rb.assigned_dock = in_dock_id
            rb.route_queue = route
            rb.planned_coords = [[round(rb.x, 2), round(rb.y, 2)]] + [
                self.nodes[n] for n in route
            ]
            rb.state = "UNDOCKING"
            rb.state_enter_t = time.monotonic()
            rb.target_name = f"Undocking -> {self.destinations[dest_id]['label']}"
            rb.target_x, rb.target_y = self.nodes[start_node]
            self._push_alert(
                rb.ns,
                f"Mission started: {rb.label} -> {self.destinations[dest_id]['label']} ({len(route)} road hops).",
                "INFO",
            )
        else:
            self._release_dock(rb)
            start_node = self._nearest_node(rb.x, rb.y)
            route = self._shortest_path(start_node, dest_id)
            rb.route_queue = route
            rb.planned_coords = [[round(rb.x, 2), round(rb.y, 2)]] + [
                self.nodes[n] for n in route
            ]
            rb.state = "NAVIGATING"
            rb.state_enter_t = time.monotonic()
            self._send_next_hop(rb)
            self._push_alert(
                rb.ns,
                f"Mission updated: {rb.label} -> {self.destinations[dest_id]['label']}.",
                "INFO",
            )

    def _inside_any_dock(self, rb: RobotState) -> Optional[str]:
        for did, d in self.docks.items():
            if math.hypot(rb.x - d.dock_x, rb.y - d.dock_y) <= 1.2:
                return did
        return None

    def _recommend_dock(self, rb: RobotState) -> ChargingDock:
        # Prefer home dock if free, else pick lowest drive_eta + queue_wait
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
                # Re-send hop once cleanly if transient Nav2 abort
                self._send_next_hop(rb)

    def _advance_route_hop(self, rb: RobotState):
        if rb.route_queue:
            rb.route_queue.pop(0)
        if rb.route_queue:
            self._send_next_hop(rb)
        else:
            self._cancel_nav(rb)
            self._drive_cmd(rb, 0.0, 0.0)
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

    def _release_dock(self, rb: RobotState):
        if rb.assigned_dock and rb.assigned_dock in self.docks:
            dock = self.docks[rb.assigned_dock]
            if dock.occupant == rb.ns:
                dock.occupant = None
                dock.status = "FREE"
        rb.assigned_dock = None

    def _drive_cmd(self, rb: RobotState, v: float, w: float):
        msg = Twist()
        msg.linear.x = float(v)
        msg.angular.z = float(w)
        self.cmd_pubs[rb.ns].publish(msg)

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
                # Strict guard: only charge if physically inside the dock pad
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

            # 3. State machine transitions
            if rb.state == "DOCKED_IDLE":
                self._drive_cmd(rb, 0.0, 0.0)

            elif rb.state == "UNDOCKING":
                dock = self.docks[rb.assigned_dock] if rb.assigned_dock else None
                if dock is None:
                    rb.state = "NAVIGATING"
                    self._send_next_hop(rb)
                    continue
                dist_from_dock = math.hypot(rb.x - dock.dock_x, rb.y - dock.dock_y)
                dist_to_pre = math.hypot(rb.x - dock.pre_x, rb.y - dock.pre_y)
                if dist_from_dock >= 8.5 or dist_to_pre <= 1.2 or (now - rb.state_enter_t > 16.0):
                    self._drive_cmd(rb, 0.0, 0.0)
                    self._release_dock(rb)
                    rb.state = "NAVIGATING"
                    rb.state_enter_t = now
                    self._send_next_hop(rb)
                else:
                    self._drive_cmd(rb, -0.60, 0.0)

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
                self._drive_cmd(rb, 0.0, 0.0)
                if now - rb.state_enter_t >= 3.0:
                    self._initiate_return_to_dock(rb, reason="Task completed")

            elif rb.state == "DOCKING":
                dock = self.docks.get(rb.assigned_dock)
                if not dock:
                    rb.state = "DOCKED_IDLE"
                    continue
                dx = dock.dock_x - rb.x
                dy = dock.dock_y - rb.y
                dist = math.hypot(dx, dy)
                if dist <= 0.45:
                    self._drive_cmd(rb, 0.0, 0.0)
                    dock.status = "CHARGING"
                    dock.occupant = rb.ns
                    rb.state = "CHARGING"
                    rb.thermal_alert = False
                    rb.planned_coords = []
                    rb.target_name = dock.label
                    rb.state_enter_t = now
                    self._push_alert(rb.ns, f"Docked at {dock.label} (dist={dist:.2f}m). Charging active!", "INFO")
                elif dist > 14.0 or (now - rb.state_enter_t > 32.0):
                    # Real fallback: never fake charging far from dock — re-route via Nav2 back to pre_dock!
                    self._drive_cmd(rb, 0.0, 0.0)
                    self._push_alert(rb.ns, f"Re-aligning approach to {dock.label}...", "WARN")
                    self._initiate_return_to_dock(rb, reason="Re-aligning dock approach")
                else:
                    desired_yaw = math.atan2(dy, dx)
                    err = wrap_angle(desired_yaw - rb.yaw)
                    v = 0.0 if abs(err) > 0.35 else min(0.50, max(0.18, 0.45 * dist))
                    w = max(-1.0, min(1.0, 2.0 * err))
                    self._drive_cmd(rb, v, w)

            elif rb.state == "CHARGING":
                self._drive_cmd(rb, 0.0, 0.0)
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
