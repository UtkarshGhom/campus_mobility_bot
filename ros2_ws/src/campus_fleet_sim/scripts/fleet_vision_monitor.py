#!/usr/bin/env python3
import json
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
from sensor_msgs.msg import Image
from std_msgs.msg import String

try:
    from ultralytics import YOLO
    import torch
    HAS_YOLO = True
except Exception:
    HAS_YOLO = False


ARUCO_ZONES = {
    24: "Zone 1 · Main Gate Avenue",
    25: "Zone 2 · SW Gate EV Dock",
    26: "Zone 3 · SE Academic EV Dock",
    27: "Zone 4 · Mid-Campus Hub Dock",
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

        self.last_proc: Dict[str, float] = {"bot_1": 0.0, "bot_2": 0.0, "bot_3": 0.0}
        self.aruco_verified: Dict[int, dict] = {}
        self.sign_events: List[dict] = []
        self.latest_frames: Dict[str, bytes] = {}

        for ns in ("bot_1", "bot_2", "bot_3"):
            self.create_subscription(
                Image,
                f"/{ns}/camera/image_raw",
                lambda msg, bot_ns=ns: self._img_cb(bot_ns, msg),
                5,
            )

        self.vision_pub = self.create_publisher(String, "/fleet/vision_events", 10)
        self.create_timer(0.5, self._publish_vision)
        self.get_logger().info("FleetVisionMonitor online (ArUco 24-27 + YOLOv8 signs).")

    def _img_cb(self, ns: str, msg: Image):
        now = time.monotonic()
        if now - self.last_proc[ns] < 0.35:
            return
        self.last_proc[ns] = now

        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception:
            return

        # 1. ArUco Detection
        corners, ids, _ = self.detector.detectMarkers(frame)
        if ids is not None:
            for i in range(len(ids)):
                mid = int(ids[i][0])
                if mid in ARUCO_ZONES:
                    aruco.drawDetectedMarkers(frame, [corners[i]], np.array([[mid]]))
                    if mid not in self.aruco_verified:
                        self.get_logger().info(f"[{ns}] Verified ArUco ID {mid}: {ARUCO_ZONES[mid]}")
                    self.aruco_verified[mid] = {
                        "id": mid,
                        "zone": ARUCO_ZONES[mid],
                        "bot": ns,
                        "ts": time.strftime("%H:%M:%S"),
                    }

        # 2. YOLOv8 Sign Detection
        if self.yolo_model is not None:
            try:
                results = self.yolo_model.predict(
                    source=frame, conf=0.80, imgsz=320, verbose=False, device=self.yolo_device
                )
                for res in results:
                    if res.boxes is None:
                        continue
                    for box in res.boxes:
                        cls_id = int(box.cls[0])
                        conf = float(box.conf[0])
                        label = self.yolo_model.names.get(cls_id, str(cls_id)).upper()
                        x1, y1, x2, y2 = map(int, box.xyxy[0])
                        cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 215, 255), 2)
                        cv2.putText(frame, f"{label} {conf:.2f}", (x1, max(18, y1 - 8)),
                                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 215, 255), 2)
                        if not self.sign_events or self.sign_events[0]["label"] != label or self.sign_events[0]["bot"] != ns:
                            self.sign_events.insert(0, {
                                "ts": time.strftime("%H:%M:%S"),
                                "bot": ns,
                                "label": label,
                                "conf": round(conf, 2),
                            })
                            self.sign_events = self.sign_events[:12]
            except Exception:
                pass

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
