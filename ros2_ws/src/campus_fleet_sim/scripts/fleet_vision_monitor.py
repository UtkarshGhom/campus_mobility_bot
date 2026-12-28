#!/usr/bin/env python3
import json
import math
import os
import time
from typing import Dict, List

import cv2
import cv2.aruco as aruco
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage, Image, LaserScan
from std_msgs.msg import String

try:
    from ultralytics import YOLO
    import torch
    HAS_YOLO = True
except Exception:
    HAS_YOLO = False


ARUCO_ZONES = {
    24: "Zone 1 · Main Gate Avenue",
    25: "Zone 2 · EV Dock 1 (SW)",
    26: "Zone 3 · EV Dock 2 (SE)",
    27: "Zone 4 · EV Dock 3 (West)",
}


class FleetVisionMonitor(Node):
    def __init__(self):
        super().__init__("fleet_vision_monitor")
        self.bridge = CvBridge()
        self.aruco_dict = aruco.getPredefinedDictionary(aruco.DICT_4X4_50)
        self.aruco_params = aruco.DetectorParameters()
        self.detector = aruco.ArucoDetector(self.aruco_dict, self.aruco_params)

        self.yolo_model = None
        self.yolo_device = "cpu"
        if HAS_YOLO:
            try:
                share = get_package_share_directory("campus_fleet_sim")
                weights = os.path.join(share, "weights", "best.pt")
                if os.path.exists(weights):
                    self.yolo_model = YOLO(weights)
                    self.yolo_device = 0 if torch.cuda.is_available() else "cpu"
                    self.get_logger().info(f"YOLOv8 loaded on device={self.yolo_device}")
            except Exception as e:
                self.get_logger().warn(f"YOLOv8 init skipped: {e}")

        self.last_cam_proc: Dict[str, float] = {"bot_1": 0.0, "bot_2": 0.0, "bot_3": 0.0}
        self.last_scan_proc: Dict[str, float] = {"bot_1": 0.0, "bot_2": 0.0, "bot_3": 0.0}
        self.aruco_verified: Dict[int, dict] = {}
        self.sign_events: List[dict] = []

        self.cam_pubs = {}
        self.lidar_pubs = {}

        for ns in ("bot_1", "bot_2", "bot_3"):
            self.create_subscription(
                Image,
                f"/{ns}/camera/image_raw",
                lambda msg, bot_ns=ns: self._img_cb(bot_ns, msg),
                5,
            )
            self.create_subscription(
                LaserScan,
                f"/{ns}/scan",
                lambda msg, bot_ns=ns: self._scan_cb(bot_ns, msg),
                qos_profile_sensor_data,
            )
            self.cam_pubs[ns] = self.create_publisher(CompressedImage, f"/fleet/cam/{ns}", 2)
            self.lidar_pubs[ns] = self.create_publisher(String, f"/fleet/lidar/{ns}", 5)

        self.vision_pub = self.create_publisher(String, "/fleet/vision_events", 10)
        self.create_timer(0.5, self._publish_vision)
        self.get_logger().info("FleetVisionMonitor online (Camera+YOLO+ArUco + Live LiDAR stream).")

    def _scan_cb(self, ns: str, msg: LaserScan):
        now = time.monotonic()
        if now - self.last_scan_proc[ns] < 0.20:
            return
        self.last_scan_proc[ns] = now

        ranges = msg.ranges
        n = len(ranges)
        if n == 0:
            return
        step = max(1, n // 72)
        pts = []
        min_r = 99.0
        valid_cnt = 0
        for i in range(0, n, step):
            r = ranges[i]
            if math.isfinite(r) and msg.range_min <= r <= msg.range_max:
                ang = msg.angle_min + i * msg.angle_increment
                pts.append([round(r * math.cos(ang), 2), round(r * math.sin(ang), 2)])
                if r < min_r:
                    min_r = r
                valid_cnt += 1

        out = String()
        out.data = json.dumps({
            "bot": ns,
            "pts": pts,
            "min_dist": round(min_r, 2) if valid_cnt else None,
            "hits": valid_cnt,
        })
        self.lidar_pubs[ns].publish(out)

    def _img_cb(self, ns: str, msg: Image):
        now = time.monotonic()
        if now - self.last_cam_proc[ns] < 0.22:
            return
        self.last_cam_proc[ns] = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        detected_labels = []

        # 1. ArUco Detection
        corners, ids, _ = self.detector.detectMarkers(frame)
        if ids is not None:
            for i in range(len(ids)):
                mid = int(ids[i][0])
                if mid in ARUCO_ZONES:
                    aruco.drawDetectedMarkers(frame, [corners[i]], np.array([[mid]]))
                    detected_labels.append(f"ArUco#{mid}")
                    if mid not in self.aruco_verified:
                        self.get_logger().info(f"[{ns}] Verified ArUco ID {mid}: {ARUCO_ZONES[mid]}")
                    self.aruco_verified[mid] = {
                        "id": mid,
                        "zone": ARUCO_ZONES[mid],
                        "bot": ns,
                        "ts": time.strftime("%H:%M:%S"),
                    }

        # 2. YOLOv8 Sign Detection (0.38 threshold + aspect-ratio filter for Gazebo lighting)
        if self.yolo_model is not None:
            try:
                results = self.yolo_model.predict(
                    source=frame, conf=0.38, imgsz=320, verbose=False, device=self.yolo_device
                )
                for res in results:
                    if res.boxes is None:
                        continue
                    for box in res.boxes:
                        cls_id = int(box.cls[0])
                        conf = float(box.conf[0])
                        label = self.yolo_model.names.get(cls_id, str(cls_id)).upper()
                        x1, y1, x2, y2 = map(int, box.xyxy[0])
                        bw, bh = max(1, x2 - x1), max(1, y2 - y1)
                        ar = bw / bh
                        if ar < 0.45 or ar > 2.2:
                            continue
                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 255), 2)
                        cv2.putText(
                            frame,
                            f"{label} {conf:.2f}",
                            (x1, max(18, y1 - 8)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.6,
                            (0, 220, 255),
                            2,
                        )
                        detected_labels.append(f"{label}({conf:.0%})")
                        if not self.sign_events or self.sign_events[0]["label"] != label or self.sign_events[0]["bot"] != ns:
                            self.sign_events.insert(0, {
                                "ts": time.strftime("%H:%M:%S"),
                                "bot": ns,
                                "label": label,
                                "conf": round(conf, 2),
                            })
                            self.sign_events = self.sign_events[:14]
            except Exception:
                pass

        # 3. HUD Stamp & Publish Compressed JPEG for Dashboard
        small = cv2.resize(frame, (480, 360))
        cv2.rectangle(small, (0, 0), (480, 28), (12, 18, 30), -1)
        status_str = f"{ns.upper()} CAM | YOLO: {'ON' if self.yolo_model else 'OFF'}"
        if detected_labels:
            status_str += " | " + ", ".join(detected_labels[:2])
        cv2.putText(small, status_str, (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.50, (80, 230, 255), 1)

        ok, enc = cv2.imencode(".jpg", small, [int(cv2.IMWRITE_JPEG_QUALITY), 72])
        if ok:
            cmsg = CompressedImage()
            cmsg.header.stamp = msg.header.stamp
            cmsg.format = "jpeg"
            cmsg.data = enc.tobytes()
            self.cam_pubs[ns].publish(cmsg)

    def _publish_vision(self):
        payload = {
            "aruco_verified": [self.aruco_verified[k] for k in sorted(self.aruco_verified.keys())],
            "aruco_total": len(ARUCO_ZONES),
            "sign_events": self.sign_events,
        }
        msg = String()
        msg.data = json.dumps(payload)
        self.vision_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = FleetVisionMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
