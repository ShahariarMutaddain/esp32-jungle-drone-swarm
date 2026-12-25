#!/usr/bin/env python3
"""
Standalone OpenCV Vision Bridge for Gazebo Harmonic (`gz-sim8`).

Subscribes to all 10 CAM drones' Gazebo camera topics:
    /cam_00/camera/image_raw .. /cam_09/camera/image_raw   (gz.msgs.Image)
And optional camera selector topic:
    /jungle_swarm/active_cam                                (gz.msgs.StringMsg)

Runs real OpenCV animal/object detection (`vision_detector.detect_frame`), draws HUD
bounding boxes + labels + confidence + distance, and publishes:
    /jungle_swarm/cv_annotated   (gz.msgs.Image, R8G8B8 -> shown in Gazebo's docked JungleVision pane!)
    /jungle_swarm/detections     (gz.msgs.StringMsg, JSON detections per frame for swarm controller)
"""

import json
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from jungle_swarm.vision_detector import detect_frame, draw_detections

REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = REPO_ROOT / "config" / "jungle_config.json"


class GzVisionBridge:
    def __init__(self, cfg: dict):
        from gz.transport13 import Node
        from gz.msgs10.image_pb2 import Image
        from gz.msgs10.stringmsg_pb2 import StringMsg

        self.Image = Image
        self.StringMsg = StringMsg
        self.cfg = cfg
        self.hfov = float(cfg["camera"]["hfov_deg"])
        self.vfov = float(cfg["camera"]["vfov_deg"])
        self.cam_drones = list(cfg["cam_drones"])
        self.active_cam = self.cam_drones[0]
        self.lock = threading.Lock()
        self.last_pub = 0.0
        self.frame_counts = {c: 0 for c in self.cam_drones}

        self.node = Node()
        self.annotated_pub = self.node.advertise(cfg["annotated_cam_topic"], Image)
        self.det_pub = self.node.advertise("/jungle_swarm/detections", StringMsg)

        self.node.subscribe(StringMsg, cfg["active_cam_topic"], self._on_active_cam)
        for cn in self.cam_drones:
            topic = cfg["camera"]["image_topic_template"].format(name=cn)
            self.node.subscribe(Image, topic, lambda msg, _cn=cn: self._on_image(_cn, msg))

        print(f"[gz_vision_bridge] Subscribed to {len(self.cam_drones)} CAM feeds.")
        print(f"[gz_vision_bridge] Publishing annotated feed -> {cfg['annotated_cam_topic']}")
        print(f"[gz_vision_bridge] Active camera selector topic -> {cfg['active_cam_topic']}")

    def _on_active_cam(self, msg):
        name = msg.data.strip()
        if name in self.frame_counts:
            with self.lock:
                self.active_cam = name
            print(f"[gz_vision_bridge] Switched Gazebo JungleVision pane -> {name}")

    def _on_image(self, cam_name: str, msg):
        w, h = msg.width, msg.height
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if arr.size != w * h * 3:
            return
        rgb = arr.reshape((h, w, 3))
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        dets = detect_frame(bgr, self.hfov, self.vfov)

        if dets:
            payload = {
                "drone": cam_name,
                "ts": time.time(),
                "detections": dets,
            }
            smsg = self.StringMsg()
            smsg.data = json.dumps(payload)
            self.det_pub.publish(smsg)

        with self.lock:
            self.frame_counts[cam_name] += 1
            is_active = (cam_name == self.active_cam)

        if is_active:
            annotated_bgr = draw_detections(bgr, dets, drone_name=f"{cam_name} (LIVE)")
            annotated_rgb = cv2.cvtColor(annotated_bgr, cv2.COLOR_BGR2RGB)
            out = self.Image()
            out.width = w
            out.height = h
            out.step = w * 3
            out.pixel_format_type = self.Image.RGB_INT8
            out.data = annotated_rgb.tobytes()
            self.annotated_pub.publish(out)


def main():
    cfg = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    try:
        GzVisionBridge(cfg)
    except ImportError:
        print("ERROR: python3-gz-transport13 / python3-gz-msgs10 not installed.")
        print("Install in WSL2 Ubuntu 24.04 with:")
        print("  sudo apt install -y python3-gz-transport13 python3-gz-msgs10 python3-opencv")
        sys.exit(1)

    try:
        while True:
            time.sleep(0.5)
    except KeyboardInterrupt:
        print("\n[gz_vision_bridge] Stopped.")


if __name__ == "__main__":
    main()
