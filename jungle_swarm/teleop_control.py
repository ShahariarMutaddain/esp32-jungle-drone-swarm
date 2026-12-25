#!/usr/bin/env python3
"""
Standalone Terminal Keyboard Controller for the 20-Drone Jungle Swarm (NO web server).

Keys (press & hold; releasing smoothly hovers):
  t       : Takeoff all 20 drones to 1.35 m hover
  l       : Auto-land all drones gently & disarm
  w / s   : Forward (+X) / Back (-X)
  a / d   : Left (+Y) / Right (-Y)
  u / h   : Lift (+Z) / Down (-Z)
  q / e   : Yaw Left / Right
  Space   : Hover / Brake
  c       : Recall all observing CAM drones back to swarm formation
  1/2/3/4 : Delta / V-Arrow / 4x5 Grid / Double 3D Ring
  n / p   : Next / Previous CAM drone shown in Gazebo's JungleVision pane
  + / -   : Speed up / slow down
  r       : Return swarm to home clearing
  x / Ctrl-C : Disarm & exit
"""

import argparse
import json
import math
import select
import sys
import termios
import time
import tty
from pathlib import Path

from jungle_swarm.swarm_core import JungleSwarmCore, quat_to_yaw

REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = REPO_ROOT / "config" / "jungle_config.json"


class GzSwarmTransport:
    """Native gz.transport13 transport for 20-drone fleet + active camera selector."""

    def __init__(self, cfg: dict, core: JungleSwarmCore):
        from gz.transport13 import Node
        from gz.msgs10.twist_pb2 import Twist
        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.msgs10.stringmsg_pb2 import StringMsg

        self.Twist = Twist
        self.Boolean = Boolean
        self.StringMsg = StringMsg
        self.node = Node()
        self.core = core
        self.pose_received = False

        self.cmd_pubs = [self.node.advertise(f"/{n}/cmd_vel", Twist) for n in cfg["drones"]]
        self.enable_pubs = [self.node.advertise(f"/{n}/enable", Boolean) for n in cfg["drones"]]
        self.active_cam_pub = self.node.advertise(cfg["active_cam_topic"], StringMsg)
        self.node.subscribe(Pose_V, cfg["pose_topic"], self._on_pose_v)

    def _on_pose_v(self, msg):
        for p in msg.pose:
            idx = self.core.name_to_idx.get(p.name)
            if idx is not None:
                yaw = quat_to_yaw(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)
                self.core.set_pose(idx, (p.position.x, p.position.y, p.position.z), yaw)
                self.pose_received = True

    def select_cam(self, cam_name: str):
        m = self.StringMsg()
        m.data = cam_name
        self.active_cam_pub.publish(m)

    def set_enabled(self, enabled: bool):
        m = self.Boolean()
        m.data = enabled
        for pub in self.enable_pubs:
            pub.publish(m)

    def send_commands(self, cmds):
        for pub, (vx, vy, vz, yr) in zip(self.cmd_pubs, cmds):
            m = self.Twist()
            m.linear.x = vx
            m.linear.y = vy
            m.linear.z = vz
            m.angular.z = yr
            pub.publish(m)


def print_banner():
    print("\n" + "=" * 70)
    print("  ESP32-S3 20-Drone Jungle Swarm Teleop (Gazebo Harmonic Native Feeds)")
    print("=" * 70)
    print("  t: Takeoff (1.35m)   l: Land & disarm   r: Return home")
    print("  w/s: Fwd / Back      a/d: Left / Right  u/h: Up / Down")
    print("  q/e: Yaw L / R       Space: Hover       c: Recall observing CAMs")
    print("  1: Delta  2: V-Arrow  3: Grid  4: Ring  n/p: Switch Gazebo CAM feed")
    print("  +/-: Speed            x / Ctrl-C: Quit & disarm")
    print("=" * 70)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--selftest", action="store_true")
    args = parser.parse_args()

    cfg = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    core = JungleSwarmCore(cfg)
    if args.selftest:
        from jungle_swarm.swarm_core import run_selftest
        run_selftest(cfg)
        return

    try:
        tx = GzSwarmTransport(cfg, core)
    except ImportError:
        print("ERROR: python3-gz-transport13 / python3-gz-msgs10 not found.")
        print("Install: sudo apt install -y python3-gz-transport13 python3-gz-msgs10")
        sys.exit(1)

    print_banner()
    cam_idx = 0
    cam_list = cfg["cam_drones"]
    fd = sys.stdin.fileno()
    old = termios.tcgetattr(fd)
    dt = 0.05
    last_print = 0.0
    last_event_printed = ""

    try:
        tty.setcbreak(fd)
        while True:
            t0 = time.time()
            while select.select([sys.stdin], [], [], 0.0)[0]:
                ch = sys.stdin.read(1).lower()
                if ch in ("x", "\x03"):
                    return
                elif ch == "t":
                    tx.set_enabled(True)
                    core.trigger_takeoff()
                elif ch == "l":
                    core.trigger_land()
                elif ch == "r":
                    tx.set_enabled(True)
                    core.trigger_home()
                elif ch == "c":
                    core.release_all()
                elif ch == " ":
                    core.trigger_hover()
                elif ch == "1":
                    core.set_formation("delta")
                elif ch == "2":
                    core.set_formation("v_arrow")
                elif ch == "3":
                    core.set_formation("grid")
                elif ch == "4":
                    core.set_formation("ring")
                elif ch == "n":
                    cam_idx = (cam_idx + 1) % len(cam_list)
                    tx.select_cam(cam_list[cam_idx])
                elif ch == "p":
                    cam_idx = (cam_idx - 1) % len(cam_list)
                    tx.select_cam(cam_list[cam_idx])
                elif ch in ("+", "="):
                    core.set_speed(core.cruise_speed + 0.2)
                elif ch in ("-", "_"):
                    core.set_speed(core.cruise_speed - 0.2)
                elif ch == "w":
                    core.set_manual(1, 0, 0, 0, 0.30)
                elif ch == "s":
                    core.set_manual(-1, 0, 0, 0, 0.30)
                elif ch == "a":
                    core.set_manual(0, 1, 0, 0, 0.30)
                elif ch == "d":
                    core.set_manual(0, -1, 0, 0, 0.30)
                elif ch == "u":
                    core.set_manual(0, 0, 1, 0, 0.30)
                elif ch == "h":
                    core.set_manual(0, 0, -1, 0, 0.30)
                elif ch == "q":
                    core.set_manual(0, 0, 0, 1, 0.30)
                elif ch == "e":
                    core.set_manual(0, 0, 0, -1, 0.30)

            cmds = core.compute_commands(dt)
            tx.send_commands(cmds)
            if not core.armed and core.mode == "idle":
                tx.set_enabled(False)

            if t0 - last_print > 0.25:
                snap = core.get_snapshot()
                lp = snap["drones"][0]
                if snap["events"] and snap["events"][0]["text"] != last_event_printed:
                    last_event_printed = snap["events"][0]["text"]
                    print(f"\n[VISION] {snap['events'][0]['ts']} {last_event_printed}")
                sys.stdout.write(
                    f"\r[{snap['mode'].upper():7s}] form={snap['formation']:7s} "
                    f"obs={snap['counts']['observing']}/10 cam={cam_list[cam_idx]} "
                    f"leader=({lp['x']:+5.2f},{lp['y']:+5.2f},{lp['z']:4.2f})m   "
                )
                sys.stdout.flush()
                last_print = t0

            rem = dt - (time.time() - t0)
            if rem > 0:
                time.sleep(rem)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old)
        tx.send_commands([(0.0, 0.0, 0.0, 0.0)] * core.n)
        tx.set_enabled(False)
        print("\nSwarm disarmed and controller exited.")


if __name__ == "__main__":
    main()
