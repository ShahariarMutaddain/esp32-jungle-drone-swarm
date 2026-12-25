#!/usr/bin/env python3
"""
Native Desktop GUI Control Panel for the 20-Drone Jungle Swarm (mirrors unit0_description/teleop_panel.py).
Uses Python built-in `tkinter` — NO web browser, NO localhost server!

Key fixes:
  - Live embedded 320x240 OpenCV-annotated camera feed RIGHT inside the Control Panel
    (uses native PPM PhotoImage — zero PIL dependency!). Switching the CAM dropdown
    immediately updates BOTH this panel AND Gazebo's docked `JungleVision` pane!
  - Returns keyboard focus right back to the panel after dropdown change so W/A/S/D never stall.
  - Shows RECALLING count clearly when CAM drones are flying back to formation.
  - Falls back cleanly to terminal `teleop_control.py` when run with `--cli` or no $DISPLAY.
"""

import json
import os
import sys
import threading
import time
from pathlib import Path

import cv2
import numpy as np

from jungle_swarm.swarm_core import JungleSwarmCore
from jungle_swarm.teleop_control import GzSwarmTransport, main as cli_main
from jungle_swarm.vision_detector import detect_frame, draw_detections

REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = REPO_ROOT / "config" / "jungle_config.json"


def bgr_to_ppm_bytes(bgr: np.ndarray) -> bytes:
    rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
    h, w = rgb.shape[:2]
    return f"P6\n{w} {h}\n255\n".encode("ascii") + rgb.tobytes()


def launch_tk_panel(cfg: dict):
    import tkinter as tk
    from tkinter import ttk
    from gz.msgs10.image_pb2 import Image as GzImage

    core = JungleSwarmCore(cfg)
    try:
        tx = GzSwarmTransport(cfg, core)
    except ImportError:
        print("ERROR: python3-gz-transport13 / python3-gz-msgs10 not found.")
        print("Install: sudo apt install -y python3-gz-transport13 python3-gz-msgs10")
        sys.exit(1)

    hfov = float(cfg["camera"]["hfov_deg"])
    vfov = float(cfg["camera"]["vfov_deg"])
    cam_lock = threading.Lock()
    cam_frames = {}
    active_cam = [cfg["cam_drones"][0]]

    # Subscribe directly to all 10 cameras so switching dropdown shows the exact feed IMMEDIATELY!
    def _make_cam_cb(cn):
        def _cb(msg):
            arr = np.frombuffer(msg.data, dtype=np.uint8)
            if arr.size == msg.width * msg.height * 3:
                bgr = cv2.cvtColor(arr.reshape((msg.height, msg.width, 3)), cv2.COLOR_RGB2BGR)
                with cam_lock:
                    cam_frames[cn] = bgr
        return _cb

    for cn in cfg["cam_drones"]:
        topic = cfg["camera"]["image_topic_template"].format(name=cn)
        tx.node.subscribe(GzImage, topic, _make_cam_cb(cn))

    stop_ev = threading.Event()

    def control_loop():
        dt = 0.05
        while not stop_ev.is_set():
            t0 = time.time()
            cmds = core.compute_commands(dt)
            tx.send_commands(cmds)
            if not core.armed and core.mode == "idle":
                tx.set_enabled(False)
            rem = dt - (time.time() - t0)
            if rem > 0:
                time.sleep(rem)

    th = threading.Thread(target=control_loop, daemon=True)
    th.start()

    root = tk.Tk()
    root.title("ESP32-S3 Jungle Swarm Control Panel")
    root.configure(bg="#111a16")
    root.geometry("450x780")

    def cmd_takeoff():
        tx.set_enabled(True)
        core.trigger_takeoff()
        root.focus_set()

    def cmd_home():
        tx.set_enabled(True)
        core.trigger_home()
        root.focus_set()

    def cmd_move(vx, vy, vz, yr):
        core.set_manual(vx, vy, vz, yr, hold_s=0.35)

    def select_cam_everywhere(cam_name: str):
        with cam_lock:
            active_cam[0] = cam_name
        # Staggered retries guarantee Gazebo bridge sees the switch even right after launch
        tx.select_cam(cam_name)
        root.after(120, lambda: tx.select_cam(cam_name))
        root.after(300, lambda: tx.select_cam(cam_name))
        root.focus_set()

    status_var = tk.StringVar(value="Mode: IDLE | Obs: 0/10 | Recalling: 0 | Animals: 0/10")
    leader_var = tk.StringVar(value="Leader: (0.00, 0.00, 0.00) m")
    event_var = tk.StringVar(value="Fly out into the jungle (W/A/S/D) — animals are at 9.6-16.8 m.")

    tk.Label(root, text="20-Drone Jungle Swarm Control", font=("TkDefaultFont", 12, "bold"),
             bg="#111a16", fg="#e6f2ec").pack(pady=(8, 4))
    tk.Label(root, textvariable=status_var, bg="#182620", fg="#34d399", pady=4).pack(fill="x", padx=12)
    tk.Label(root, textvariable=leader_var, bg="#111a16", fg="#9cb5a8").pack(pady=3)

    # Embedded Live CAM Feed Preview (updates immediately when dropdown changes!)
    blank = np.full((240, 320, 3), (18, 28, 24), dtype=np.uint8)
    cv2.putText(blank, "cam_00 waiting...", (80, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (140, 190, 170), 1)
    photo_ref = [tk.PhotoImage(data=bgr_to_ppm_bytes(blank))]
    cam_label = tk.Label(root, image=photo_ref[0], bg="#0c1411", bd=1, relief="solid")
    cam_label.pack(pady=4)

    f_cam = tk.Frame(root, bg="#111a16")
    f_cam.pack(pady=4)
    tk.Label(f_cam, text="Active CAM Feed (Panel + Gazebo):", bg="#111a16", fg="#e6f2ec").pack(side="left", padx=4)
    cam_var = tk.StringVar(value=cfg["cam_drones"][0])
    cam_box = ttk.Combobox(f_cam, textvariable=cam_var, values=cfg["cam_drones"], state="readonly", width=10)
    cam_box.pack(side="left", padx=4)
    cam_box.bind("<<ComboboxSelected>>", lambda _e: select_cam_everywhere(cam_var.get()))

    # Flight actions
    f_act = tk.Frame(root, bg="#111a16")
    f_act.pack(pady=5)
    for txt, col, fn in [
        ("Takeoff (T)", "#0f5c45", cmd_takeoff),
        ("Hover (Space)", "#6b4a10", lambda: (core.trigger_hover(), root.focus_set())),
        ("Home (R)", "#1a3b52", cmd_home),
        ("Land (L)", "#6b1f1f", lambda: (core.trigger_land(), root.focus_set())),
    ]:
        tk.Button(f_act, text=txt, bg=col, fg="white", width=11, command=fn).pack(side="left", padx=3)

    # D-Pad
    f_pad = tk.Frame(root, bg="#111a16")
    f_pad.pack(pady=5)
    pad_buttons = [
        (0, 0, "U Up",    (0, 0, 1, 0)),
        (0, 1, "W Fwd",   (1, 0, 0, 0)),
        (0, 2, "H Down",  (0, 0, -1, 0)),
        (0, 3, "Q Yaw+",  (0, 0, 0, 1)),
        (1, 0, "A Left",  (0, 1, 0, 0)),
        (1, 1, "S Back",  (-1, 0, 0, 0)),
        (1, 2, "D Right", (0, -1, 0, 0)),
        (1, 3, "E Yaw-",  (0, 0, 0, -1)),
    ]
    for r, c, label, vec in pad_buttons:
        tk.Button(f_pad, text=label, bg="#1e3129", fg="#e6f2ec", width=9, height=2,
                  command=lambda v=vec: cmd_move(*v)).grid(row=r, column=c, padx=3, pady=3)

    # Formations
    f_form = tk.Frame(root, bg="#111a16")
    f_form.pack(pady=4)
    for txt, nm in [("1 Delta", "delta"), ("2 V-Arrow", "v_arrow"), ("3 Grid", "grid"), ("4 Ring", "ring")]:
        tk.Button(f_form, text=txt, bg="#193340", fg="#e6f2ec", width=10,
                  command=lambda n=nm: (core.set_formation(n), root.focus_set())).pack(side="left", padx=3)

    tk.Button(root, text="Recall All Observing CAM Drones (C)", bg="#7c4a10", fg="white",
              command=lambda: (core.release_all(), root.focus_set())).pack(fill="x", padx=20, pady=5)

    # Speed slider
    f_spd = tk.Frame(root, bg="#111a16")
    f_spd.pack(fill="x", padx=24, pady=3)
    tk.Label(f_spd, text="Speed (m/s)", bg="#111a16", fg="#9cb5a8").pack(side="left")
    tk.Scale(f_spd, from_=0.3, to=2.4, resolution=0.1, orient="horizontal", bg="#111a16",
             fg="#e6f2ec", highlightthickness=0,
             command=lambda v: core.set_speed(float(v))).pack(side="left", fill="x", expand=True, padx=8)

    tk.Label(root, textvariable=event_var, bg="#182620", fg="#facc15", wraplength=410,
             justify="left", pady=6, padx=6).pack(fill="x", padx=12, pady=(6, 4))

    kmap = {
        "w": (1, 0, 0, 0), "s": (-1, 0, 0, 0), "a": (0, 1, 0, 0), "d": (0, -1, 0, 0),
        "u": (0, 0, 1, 0), "h": (0, 0, -1, 0), "q": (0, 0, 0, 1), "e": (0, 0, 0, -1),
    }

    def on_key(ev):
        if ev.widget == cam_box:
            return
        k = ev.keysym.lower()
        if k in kmap:
            cmd_move(*kmap[k])
        elif k == "t":
            cmd_takeoff()
        elif k == "l":
            core.trigger_land()
        elif k == "r":
            cmd_home()
        elif k == "c":
            core.release_all()
        elif k == "space":
            core.trigger_hover()
        elif k == "n":
            idx = (cfg["cam_drones"].index(active_cam[0]) + 1) % len(cfg["cam_drones"])
            cam_var.set(cfg["cam_drones"][idx])
            select_cam_everywhere(cfg["cam_drones"][idx])
        elif k == "p":
            idx = (cfg["cam_drones"].index(active_cam[0]) - 1) % len(cfg["cam_drones"])
            cam_var.set(cfg["cam_drones"][idx])
            select_cam_everywhere(cfg["cam_drones"][idx])
        elif k in ("1", "2", "3", "4"):
            core.set_formation(["delta", "v_arrow", "grid", "ring"][int(k) - 1])

    root.bind("<KeyPress>", on_key)

    def refresh_cam():
        with cam_lock:
            cn = active_cam[0]
            frame = cam_frames.get(cn)
        if frame is None:
            view = np.full((240, 320, 3), (18, 28, 24), dtype=np.uint8)
            cv2.putText(view, f"{cn} - waiting for frame", (50, 125), cv2.FONT_HERSHEY_SIMPLEX, 0.52, (160, 210, 185), 1)
        else:
            dets = detect_frame(frame, hfov, vfov)
            view = draw_detections(frame, dets, drone_name=cn)
        photo = tk.PhotoImage(data=bgr_to_ppm_bytes(view))
        photo_ref[0] = photo
        cam_label.configure(image=photo)
        root.after(250, refresh_cam)

    def refresh_status():
        snap = core.get_snapshot()
        lp = snap["drones"][0]
        status_var.set(
            f"Mode: {snap['mode'].upper()} | Form: {snap['formation']} | "
            f"Obs: {snap['counts']['observing']} | Ret: {snap['counts']['recalling']} | "
            f"Animals: {snap['counts']['spotted_animals']}/10"
        )
        leader_var.set(f"Leader: ({lp['x']:+.2f}, {lp['y']:+.2f}, {lp['z']:.2f}) m")
        if snap["events"]:
            ev = snap["events"][0]
            event_var.set(f"[{ev['ts']}] {ev['text']}")
        root.after(220, refresh_status)

    def on_close():
        stop_ev.set()
        tx.send_commands([(0.0, 0.0, 0.0, 0.0)] * core.n)
        tx.set_enabled(False)
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    select_cam_everywhere(cfg["cam_drones"][0])
    refresh_cam()
    refresh_status()
    root.mainloop()


def main():
    cfg = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    if "--cli" in sys.argv or not os.environ.get("DISPLAY"):
        sys.argv = [a for a in sys.argv if a != "--cli"]
        cli_main()
    else:
        try:
            launch_tk_panel(cfg)
        except Exception as exc:
            print(f"GUI Control Panel unavailable ({exc}) -> falling back to terminal teleop.")
            cli_main()


if __name__ == "__main__":
    main()
