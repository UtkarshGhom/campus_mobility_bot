#!/usr/bin/env python3
import json
import math
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional

import rclpy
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
    pre_x: float
    pre_y: float
    status: str = "FREE"  # FREE, RESERVED, CHARGING
    occupant: Optional[str] = None
    queue: List[str] = field(default_factory=list)


@dataclass
class RobotState:
    ns: str
    label: str
    color_hex: str
    spawn_x: float
    spawn_y: float
    spawn_yaw: float
    x: float
    y: float
    yaw: float
    vx: float = 0.0
    wz: float = 0.0
    soc: float = 80.0
    voltage: float = 25.4
    current: float = -2.0
    temp_c: float = 29.5
    soh: float = 98.5
    state: str = "INIT"  # INIT, PATROL, GOING_TO_DOCK, DOCKING, CHARGING, UNDOCKING, YIELDING
    thermal_alert: bool = False
    target_name: str = ""
    target_x: float = 0.0
    target_y: float = 0.0
    assigned_dock: Optional[str] = None
    patrol_idx: int = 0
    nav_goal_handle: Optional[object] = None
    nav_active: bool = False
    nav_ready: bool = False
    goal_seq: int = 0
    state_enter_t: float = 0.0
    last_goal_sent_t: float = 0.0
    trail: List[List[float]] = field(default_factory=list)
    last_trail_x: float = 0.0
    last_trail_y: float = 0.0


WAYPOINTS = {
    "Main_Gate_Avenue": (0.0, -92.0, 1.5708),
    "Plaza_South_West": (-28.0, -82.0, 2.35),
    "Plaza_South_East": (24.0, -88.0, 0.78),
    "Plaza_West_Side": (-42.0, -55.0, 0.0),
    "Plaza_East_Side": (36.0, -64.0, 2.35),
    "South_West_Corner": (-45.0, -88.0, 3.1416),
    "West_Road_South": (-120.0, -95.0, 1.5708),
    "West_Road_Mid": (-120.0, 15.0, 1.5708),
    "Mid_Hub_West": (-60.0, 64.0, 0.0),
}

PATROL_ROUTES = {
    "bot_1": ["Main_Gate_Avenue", "Plaza_South_West", "Plaza_South_East", "Main_Gate_Avenue"],
    "bot_2": ["Plaza_South_East", "Main_Gate_Avenue", "Plaza_South_West", "Plaza_East_Side"],
    "bot_3": ["South_West_Corner", "West_Road_South", "West_Road_Mid", "Mid_Hub_West", "Plaza_South_West"],
}


class FleetChargingManager(Node):
    def __init__(self):
        super().__init__("fleet_charging_manager")

        self.declare_parameter("low_soc_threshold", 25.0)
        self.declare_parameter("full_soc_threshold", 92.0)
        self.declare_parameter("charge_rate_pct_per_s", 6.5)
        self.declare_parameter("base_drain_pct_per_s", 0.35)
        self.declare_parameter("drive_drain_pct_per_s", 0.65)
        self.declare_parameter("startup_delay_s", 8.0)

        self.low_soc = float(self.get_parameter("low_soc_threshold").value)
        self.full_soc = float(self.get_parameter("full_soc_threshold").value)
        self.charge_rate = float(self.get_parameter("charge_rate_pct_per_s").value)
        self.base_drain = float(self.get_parameter("base_drain_pct_per_s").value)
        self.drive_drain = float(self.get_parameter("drive_drain_pct_per_s").value)
        self.startup_delay = float(self.get_parameter("startup_delay_s").value)
        self.start_wall_t = time.monotonic()

        self.docks: Dict[str, ChargingDock] = {
            "dock_1": ChargingDock("dock_1", "SW Gate Charger", -22.0, -95.0, math.pi, -19.6, -95.0),
            "dock_2": ChargingDock("dock_2", "SE Academic Charger", 26.0, -72.0, 0.0, 23.6, -72.0),
            "dock_3": ChargingDock("dock_3", "Mid-Campus Hub Charger", -36.0, 64.0, math.pi / 2.0, -36.0, 61.6),
        }

        self.robots: Dict[str, RobotState] = {
            "bot_1": RobotState("bot_1", "EV-Bot 1 (Blue)", "#1E88E5", 0.0, -108.0, math.pi / 2.0, 0.0, -108.0, math.pi / 2.0, soc=78.0, soh=99.1, patrol_idx=0),
            "bot_2": RobotState("bot_2", "EV-Bot 2 (Green)", "#2E7D32", 36.0, -64.0, 2.35, 36.0, -64.0, 2.35, soc=38.0, soh=97.8, patrol_idx=0),
            "bot_3": RobotState("bot_3", "EV-Bot 3 (Amber)", "#FB8C00", -42.0, -55.0, 0.0, -42.0, -55.0, 0.0, soc=91.0, soh=98.6, patrol_idx=0),
        }

        self.nav_clients: Dict[str, ActionClient] = {}
        self.cmd_pubs = {}
        self.bat_pubs = {}
        self.alerts: List[dict] = []

        for ns, rb in self.robots.items():
            rb.last_trail_x = rb.x
            rb.last_trail_y = rb.y
            rb.trail.append([round(rb.x, 2), round(rb.y, 2)])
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
        self.create_timer(0.5, self._publish_telemetry)
        self._push_alert("SYSTEM", "Fleet & Smart EV Charging Coordinator online.")
        self.get_logger().info("FleetChargingManager initialized for 3 EV bots & 3 charging docks.")

    def _push_alert(self, source: str, message: str, level: str = "INFO"):
        self.alerts.insert(0, {
            "ts": time.strftime("%H:%M:%S"),
            "source": source,
            "level": level,
            "message": message,
        })
        self.alerts = self.alerts[:18]

    def _odom_cb(self, ns: str, msg: Odometry):
        rb = self.robots[ns]
        # DiffDrive publishes pose in <ns>/odom aligned to spawn pose in map
        lx = msg.pose.pose.position.x
        ly = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        lyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        cos_s = math.cos(rb.spawn_yaw)
        sin_s = math.sin(rb.spawn_yaw)
        rb.x = rb.spawn_x + (lx * cos_s - ly * sin_s)
        rb.y = rb.spawn_y + (lx * sin_s + ly * cos_s)
        rb.yaw = wrap_angle(rb.spawn_yaw + lyaw)
        rb.vx = msg.twist.twist.linear.x
        rb.wz = msg.twist.twist.angular.z

        if math.hypot(rb.x - rb.last_trail_x, rb.y - rb.last_trail_y) >= 1.2:
            rb.last_trail_x = rb.x
            rb.last_trail_y = rb.y
            rb.trail.append([round(rb.x, 2), round(rb.y, 2)])
            if len(rb.trail) > 90:
                rb.trail.pop(0)

    def _command_cb(self, msg: String):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        cmd = data.get("cmd")
        bot = data.get("bot")
        if cmd == "force_low_battery" and bot in self.robots:
            rb = self.robots[bot]
            rb.soc = 19.0
            self._push_alert(bot, f"Manual low-battery drill triggered (SoC={rb.soc:.1f}%)", "WARN")
        elif cmd == "thermal_anomaly" and bot in self.robots:
            rb = self.robots[bot]
            rb.thermal_alert = True
            rb.temp_c = 59.5
            rb.soc = min(rb.soc, 22.0)
            self._push_alert(bot, "Thermal anomaly detected (59.5°C)! Routing to charger.", "ERROR")
        elif cmd == "send_goal" and bot in self.robots:
            wp_name = data.get("waypoint")
            if wp_name in WAYPOINTS:
                rb = self.robots[bot]
                if rb.state in ("PATROL", "INIT"):
                    x, y, yaw = WAYPOINTS[wp_name]
                    self._cancel_nav(rb)
                    rb.state = "PATROL"
                    rb.target_name = wp_name
                    rb.target_x, rb.target_y = x, y
                    self._send_nav_goal(rb, x, y, yaw)
                    self._push_alert(bot, f"Dispatched to {wp_name}", "INFO")
        elif cmd == "reset_batteries":
            for idx, (ns, rb) in enumerate(self.robots.items()):
                rb.soc = [82.0, 74.0, 91.0][idx]
                rb.temp_c = 29.5
                rb.thermal_alert = False
            self._push_alert("SYSTEM", "Battery states & thermal alerts reset.", "INFO")

    def _recommend_dock(self, rb: RobotState) -> Optional[ChargingDock]:
        best_dock = None
        best_score = float("inf")
        for dock in self.docks.values():
            if dock.occupant == rb.ns:
                return dock
            dist = math.hypot(rb.x - dock.pre_x, rb.y - dock.pre_y)
            drive_eta = dist / 1.1
            wait_eta = 0.0
            if dock.status == "CHARGING" and dock.occupant in self.robots:
                occ = self.robots[dock.occupant]
                wait_eta = max(2.0, (self.full_soc - occ.soc) / max(self.charge_rate, 0.5))
            elif dock.status == "RESERVED":
                wait_eta = 18.0
            wait_eta += len(dock.queue) * 15.0
            score = drive_eta + wait_eta
            if score < best_score:
                best_score = score
                best_dock = dock
        return best_dock

    def _estimate_dock_wait(self, dock: ChargingDock) -> float:
        wait = 0.0
        if dock.status == "CHARGING" and dock.occupant in self.robots:
            occ = self.robots[dock.occupant]
            wait = max(1.0, (self.full_soc - occ.soc) / max(self.charge_rate, 0.5))
        elif dock.status == "RESERVED":
            wait = 14.0
        return round(wait + len(dock.queue) * 12.0, 1)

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

        if rb.state == "GOING_TO_DOCK" and rb.assigned_dock:
            dock = self.docks[rb.assigned_dock]
            dist_pre = math.hypot(rb.x - dock.pre_x, rb.y - dock.pre_y)
            if status == GoalStatus.STATUS_SUCCEEDED or dist_pre < 1.2:
                rb.state = "DOCKING"
                rb.state_enter_t = time.monotonic()
                self._push_alert(rb.ns, f"Reached {dock.label} pre-dock bay. Aligning...", "INFO")
            else:
                self._send_nav_goal(rb, dock.pre_x, dock.pre_y, dock.dock_yaw)
        elif rb.state == "PATROL" and status == GoalStatus.STATUS_SUCCEEDED:
            route = PATROL_ROUTES[rb.ns]
            rb.patrol_idx = (rb.patrol_idx + 1) % len(route)
            self._dispatch_next_patrol(rb)

    def _cancel_nav(self, rb: RobotState):
        rb.goal_seq += 1
        if rb.nav_goal_handle is not None:
            try:
                rb.nav_goal_handle.cancel_goal_async()
            except Exception:
                pass
        rb.nav_active = False
        rb.nav_goal_handle = None

    def _dispatch_next_patrol(self, rb: RobotState):
        route = PATROL_ROUTES[rb.ns]
        wp_name = route[rb.patrol_idx]
        x, y, yaw = WAYPOINTS[wp_name]
        rb.target_name = wp_name
        rb.target_x, rb.target_y = x, y
        self._send_nav_goal(rb, x, y, yaw)

    def _release_dock(self, rb: RobotState):
        if rb.assigned_dock and rb.assigned_dock in self.docks:
            dock = self.docks[rb.assigned_dock]
            if dock.occupant == rb.ns:
                dock.occupant = None
                dock.status = "FREE"
            if rb.ns in dock.queue:
                dock.queue.remove(rb.ns)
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

        if now - self.start_wall_t < self.startup_delay:
            return

        for ns, rb in self.robots.items():
            if not rb.nav_ready:
                if self.nav_clients[ns].server_is_ready():
                    rb.nav_ready = True
                    rb.state = "PATROL"
                    self._dispatch_next_patrol(rb)
                continue

            # Update Simulated EV Battery BMS
            speed_mag = abs(rb.vx)
            if rb.state == "CHARGING":
                rb.soc = min(100.0, rb.soc + self.charge_rate * dt)
                rb.current = 18.5
                target_temp = 58.0 if rb.thermal_alert else 34.5
                rb.temp_c += (target_temp - rb.temp_c) * 0.08
            else:
                drain = (self.base_drain + self.drive_drain * speed_mag) * dt
                rb.soc = max(0.0, rb.soc - drain)
                rb.current = -(2.1 + 6.5 * speed_mag)
                target_temp = 59.0 if rb.thermal_alert else (29.0 + 3.5 * speed_mag)
                rb.temp_c += (target_temp - rb.temp_c) * 0.05

            rb.voltage = round(21.4 + 4.8 * (rb.soc / 100.0) + (0.45 if rb.state == "CHARGING" else -0.15 * speed_mag), 2)
            self._publish_battery_msg(rb)

            # Check low-battery / thermal emergency trigger
            if rb.state == "PATROL" and (rb.soc <= self.low_soc or rb.thermal_alert):
                dock = self._recommend_dock(rb)
                if dock is not None:
                    self._cancel_nav(rb)
                    rb.assigned_dock = dock.dock_id
                    rb.target_name = dock.label
                    rb.target_x, rb.target_y = dock.pre_x, dock.pre_y
                    if dock.status == "FREE":
                        dock.status = "RESERVED"
                        dock.occupant = rb.ns
                    else:
                        if rb.ns not in dock.queue:
                            dock.queue.append(rb.ns)
                    rb.state = "GOING_TO_DOCK"
                    rb.state_enter_t = now
                    self._send_nav_goal(rb, dock.pre_x, dock.pre_y, dock.dock_yaw)
                    self._push_alert(
                        rb.ns,
                        f"Low battery ({rb.soc:.0f}%) -> Allocated {dock.label} (est wait {self._estimate_dock_wait(dock):.0f}s)",
                        "WARN",
                    )
                    continue

            # Handle docking state machine
            if rb.state == "GOING_TO_DOCK" and rb.assigned_dock:
                dock = self.docks[rb.assigned_dock]
                # Promote from queue if dock became free
                if dock.status == "FREE":
                    dock.status = "RESERVED"
                    dock.occupant = rb.ns
                    if rb.ns in dock.queue:
                        dock.queue.remove(rb.ns)
                dist_pre = math.hypot(rb.x - dock.pre_x, rb.y - dock.pre_y)
                if dist_pre < 0.85 and (dock.occupant == rb.ns or dock.status == "FREE"):
                    self._cancel_nav(rb)
                    dock.status = "RESERVED"
                    dock.occupant = rb.ns
                    rb.state = "DOCKING"
                    rb.state_enter_t = now
                elif not rb.nav_active and now - rb.last_goal_sent_t > 3.0:
                    self._send_nav_goal(rb, dock.pre_x, dock.pre_y, dock.dock_yaw)

            elif rb.state == "DOCKING" and rb.assigned_dock:
                dock = self.docks[rb.assigned_dock]
                dx = dock.dock_x - rb.x
                dy = dock.dock_y - rb.y
                dist = math.hypot(dx, dy)
                if dist < 0.30:
                    self._drive_cmd(rb, 0.0, 0.0)
                    dock.status = "CHARGING"
                    dock.occupant = rb.ns
                    rb.state = "CHARGING"
                    rb.thermal_alert = False
                    rb.state_enter_t = now
                    self._push_alert(rb.ns, f"Docked at {dock.label}. Fast charging active!", "INFO")
                elif now - rb.state_enter_t > 20.0:
                    self._drive_cmd(rb, 0.0, 0.0)
                    dock.status = "CHARGING"
                    dock.occupant = rb.ns
                    rb.state = "CHARGING"
                    rb.state_enter_t = now
                else:
                    desired_yaw = math.atan2(dy, dx)
                    err = wrap_angle(desired_yaw - rb.yaw)
                    v = 0.0 if abs(err) > 0.45 else min(0.45, max(0.15, 0.5 * dist))
                    w = max(-0.9, min(0.9, 1.8 * err))
                    self._drive_cmd(rb, v, w)

            elif rb.state == "CHARGING":
                self._drive_cmd(rb, 0.0, 0.0)
                if rb.soc >= self.full_soc:
                    rb.state = "UNDOCKING"
                    rb.state_enter_t = now
                    self._push_alert(rb.ns, f"Charged to {rb.soc:.0f}%. Undocking & resuming patrol.", "INFO")

            elif rb.state == "UNDOCKING":
                # Reverse cleanly back to pre_dock area for 2.5 seconds
                if now - rb.state_enter_t < 2.8:
                    self._drive_cmd(rb, -0.55, 0.0)
                else:
                    self._drive_cmd(rb, 0.0, 0.0)
                    self._release_dock(rb)
                    rb.state = "PATROL"
                    self._dispatch_next_patrol(rb)

            elif rb.state == "PATROL":
                if not rb.nav_active and now - rb.last_goal_sent_t > 4.0:
                    self._dispatch_next_patrol(rb)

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
            else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING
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
            "robots": {
                ns: {
                    "ns": ns,
                    "label": rb.label,
                    "color": rb.color_hex,
                    "x": round(rb.x, 2),
                    "y": round(rb.y, 2),
                    "yaw": round(rb.yaw, 2),
                    "speed": round(abs(rb.vx), 2),
                    "soc": round(rb.soc, 1),
                    "voltage": rb.voltage,
                    "current": round(rb.current, 1),
                    "temp_c": round(rb.temp_c, 1),
                    "soh": rb.soh,
                    "state": rb.state,
                    "thermal_alert": rb.thermal_alert,
                    "target_name": rb.target_name,
                    "target_x": round(rb.target_x, 2),
                    "target_y": round(rb.target_y, 2),
                    "assigned_dock": rb.assigned_dock,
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
                    "queue": d.queue,
                    "est_wait_s": self._estimate_dock_wait(d),
                }
                for did, d in self.docks.items()
            },
            "waypoints": {k: [v[0], v[1]] for k, v in WAYPOINTS.items()},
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
