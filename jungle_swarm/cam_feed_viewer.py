#!/usr/bin/env python3
"""
Standalone OpenCV Multi-Camera Feed Viewer for the 10 CAM Drones.

Usage:
  Grid of all 10 CAM drones (2x5 mosaic):
      python3 -m jungle_swarm.cam_feed_viewer --grid
  Single large feed for one CAM drone (n/p to cycle):
      python3 -m jungle_swarm.cam_feed_viewer --cam cam_03
"""

import argparse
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


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--grid", action="store_true", help="Show 2x5 mosaic of all 10 CAM drones")
    parser.add_argument("--cam", default="cam_00", help="Initial single CAM drone name")
    args = parser.parse_args()

    cfg = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    cams = list(cfg["cam_drones"])
    hfov = float(cfg["camera"]["hfov_deg"])
    vfov = float(cfg["camera"]["vfov_deg"])
    lock = threading.Lock()
    frames = {}

    try:
        from gz.transport13 import Node
        from gz.msgs10.image_pb2 import Image
    except ImportError:
        print("ERROR: python3-gz-transport13 / python3-gz-msgs10 not installed.")
        sys.exit(1)

    node = Node()
    for cn in cams:
        topic = cfg["camera"]["image_topic_template"].format(name=cn)

        def _cb(msg, _cn=cn):
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if arr.size == msg.width * msg.height * 3:
                bgr = cv2.cvtColor(arr.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
                with lock:
                    frames[_cn] = bgr

        node.subscribe(Image, topic, _cb)

    cur_idx = cams.index(args.cam) if args.cam in cams else 0
    win = "ESP32-S3 Jungle CAM Feed Viewer (n/p switch, g grid, q quit)"
    show_grid = args.grid
    print(f"[cam_feed_viewer] Subscribed to {len(cams)} CAM feeds. Keys: n/p switch | g toggle grid | q quit")

    try:
        while True:
            if show_grid:
                tiles = []
                for cn in cams:
                    with lock:
                        fr = frames.get(cn)
                    if fr is None:
                        tile = np.full((180, 240, 3), (20, 30, 26), dtype=np.uint8)
                        cv2.putText(tile, f"{cn}: no frame", (45, 95), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (140, 180, 160), 1)
                    else:
                        dets = detect_frame(fr, hfov, vfov)
                        tile = cv2.resize(draw_detections(fr, dets, cn), (240, 180))
                    tiles.append(tile)
                canvas = np.vstack([np.hstack(tiles[:5]), np.hstack(tiles[5:])])
            else:
                cn = cams[cur_idx]
                with lock:
                    fr = frames.get(cn)
                if fr is None:
                    canvas = np.full((360, 480, 3), (20, 30, 26), dtype=np.uint8)
                    cv2.putText(canvas, f"{cn}: waiting for Gazebo frame...", (90, 185), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (150, 210, 185), 1)
                else:
                    dets = detect_frame(fr, hfov, vfov)
                    canvas = cv2.resize(draw_detections(fr, dets, f"{cn} LIVE"), (640, 480))
            cv2.imshow(win, canvas)
            k = cv2.waitKey(80) & 0xFF
            if k in (ord("q"), 27):
                break
            elif k == ord("n"):
                cur_idx = (cur_idx + 1) % len(cams)
            elif k == ord("p"):
                cur_idx = (cur_idx - 1) % len(cams)
            elif k == ord("g"):
                show_grid = not show_grid
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
