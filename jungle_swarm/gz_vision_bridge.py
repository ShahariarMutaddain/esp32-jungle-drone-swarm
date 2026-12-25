#!/usr/bin/env python3
"""
Optimized OpenCV Vision Bridge for Gazebo Harmonic (`gz-sim8`).

Fixes & optimizations:
  - Caches latest frame for every CAM drone (cam_00..cam_09).
  - Instantly republishes the newly selected camera's cached annotated frame
    the moment `/jungle_swarm/active_cam` changes (or a clear status card if
    Gazebo has not yet emitted a frame for that camera).
  - Stamps `header.stamp` + `frame_id` on every published Image so Gazebo's
    docked `ImageDisplay` ("JungleVision") never drops frames.
  - Runs full-rate OpenCV detection on the active camera and throttles
    background cameras to ~1.2 Hz to keep WSL2 CPU usage low.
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


def make_waiting_card(cam_name: str, width: int = 320, height: int = 240) -> np.ndarray:
    img = np.full((height, width, 3), (20, 30, 26), dtype=np.uint8)
    cv2.putText(img, f"{cam_name} SELECTED", (60, 108), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (52, 211, 153), 2, cv2.LINE_AA)
    cv2.putText(img, "Waiting for Gazebo frame...", (48, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 220, 210), 1, cv2.LINE_AA)
    return img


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
        self.last_frames = {}
        self.last_dets = {c: [] for c in self.cam_drones}
        self.last_bg_cv = {c: 0.0 for c in self.cam_drones}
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
        print(f"[gz_vision_bridge] Listening for camera switch -> {cfg['active_cam_topic']}")

    def _publish_annotated(self, cam_name: str, bgr: np.ndarray, dets: list):
        annotated_bgr = draw_detections(bgr, dets, drone_name=f"{cam_name} (LIVE)")
        annotated_rgb = cv2.cvtColor(annotated_bgr, cv2.COLOR_BGR2RGB)
        h, w = annotated_rgb.shape[:2]
        out = self.Image()
        now = time.time()
        out.header.stamp.sec = int(now)
        out.header.stamp.nsec = int((now - int(now)) * 1e9)
        d = out.header.data.add()
        d.key = "frame_id"
        d.value.append(f"{cam_name}/camera_optical_frame")
        out.width = w
        out.height = h
        out.step = w * 3
        out.pixel_format_type = self.Image.RGB_INT8
        out.data = annotated_rgb.tobytes()
        self.annotated_pub.publish(out)

    def _on_active_cam(self, msg):
        name = msg.data.strip()
        if name not in self.frame_counts:
            return
        with self.lock:
            changed = (name != self.active_cam)
            self.active_cam = name
            cached = self.last_frames.get(name)
            dets = list(self.last_dets.get(name, []))
        if changed:
            print(f"[gz_vision_bridge] Active feed -> {name} (cached={cached is not None})")
        frame = cached if cached is not None else make_waiting_card(name)
        self._publish_annotated(name, frame, dets)

    def _on_image(self, cam_name: str, msg):
        w, h = msg.width, msg.height
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        if arr.size != w * h * 3:
            return
        rgb = arr.reshape((h, w, 3))
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        now = time.time()

        with self.lock:
            self.last_frames[cam_name] = bgr
            self.frame_counts[cam_name] += 1
            is_active = (cam_name == self.active_cam)
            run_cv = is_active or (now - self.last_bg_cv[cam_name]) >= 0.85
            if run_cv:
                self.last_bg_cv[cam_name] = now

        if run_cv:
            dets = detect_frame(bgr, self.hfov, self.vfov)
            with self.lock:
                self.last_dets[cam_name] = dets
            if dets:
                smsg = self.StringMsg()
                smsg.data = json.dumps({"drone": cam_name, "ts": now, "detections": dets})
                self.det_pub.publish(smsg)
        else:
            with self.lock:
                dets = list(self.last_dets[cam_name])

        if is_active:
            self._publish_annotated(cam_name, bgr, dets)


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
