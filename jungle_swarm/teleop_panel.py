#!/usr/bin/env python3
"""
Native Desktop GUI Control Panel for the 20-Drone Jungle Swarm (mirrors unit0_description/teleop_panel.py).
Uses Python built-in `tkinter` — NO web browser, NO localhost server!
Automatically falls back to terminal `teleop_control.py` when no DISPLAY is available.
"""

import json
import os
import sys
import threading
import time
from pathlib import Path

from jungle_swarm.swarm_core import JungleSwarmCore
from jungle_swarm.teleop_control import GzSwarmTransport, main as cli_main

REPO_ROOT = Path(__file__).resolve().parents[1]
CONFIG_PATH = REPO_ROOT / "config" / "jungle_config.json"


def launch_tk_panel(cfg: dict):
    import tkinter as tk
    from tkinter import ttk

    core = JungleSwarmCore(cfg)
    try:
        tx = GzSwarmTransport(cfg, core)
    except ImportError:
        print("ERROR: python3-gz-transport13 / python3-gz-msgs10 not found.")
        print("Install: sudo apt install -y python3-gz-transport13 python3-gz-msgs10")
        sys.exit(1)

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
    root.geometry("430x520")

    def cmd_takeoff():
        tx.set_enabled(True)
        core.trigger_takeoff()

    def cmd_home():
        tx.set_enabled(True)
        core.trigger_home()

    def cmd_move(vx, vy, vz, yr):
        core.set_manual(vx, vy, vz, yr, hold_s=0.35)

    # Top status
    status_var = tk.StringVar(value="Mode: IDLE | Observing: 0/10 | Animals: 0/10")
    leader_var = tk.StringVar(value="Leader: (0.00, 0.00, 0.00) m")
    event_var = tk.StringVar(value="No animal sightings yet.")

    tk.Label(root, text="20-Drone Jungle Swarm Control", font=("TkDefaultFont", 12, "bold"),
             bg="#111a16", fg="#e6f2ec").pack(pady=(10, 4))
    tk.Label(root, textvariable=status_var, bg="#182620", fg="#34d399", pady=4).pack(fill="x", padx=12)
    tk.Label(root, textvariable=leader_var, bg="#111a16", fg="#9cb5a8").pack(pady=4)

    # Flight actions
    f_act = tk.Frame(root, bg="#111a16")
    f_act.pack(pady=6)
    for txt, col, fn in [
        ("Takeoff (T)", "#0f5c45", cmd_takeoff),
        ("Hover (Space)", "#6b4a10", core.trigger_hover),
        ("Home (R)", "#1a3b52", cmd_home),
        ("Land (L)", "#6b1f1f", core.trigger_land),
    ]:
        tk.Button(f_act, text=txt, bg=col, fg="white", width=11, command=fn).pack(side="left", padx=3)

    # D-Pad (W/A/S/D/U/H + Q/E)
    f_pad = tk.Frame(root, bg="#111a16")
    f_pad.pack(pady=8)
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
    f_form.pack(pady=6)
    for txt, nm in [("1 Delta", "delta"), ("2 V-Arrow", "v_arrow"), ("3 Grid", "grid"), ("4 Ring", "ring")]:
        tk.Button(f_form, text=txt, bg="#193340", fg="#e6f2ec", width=10,
                  command=lambda n=nm: core.set_formation(n)).pack(side="left", padx=3)

    # Recall button
    tk.Button(root, text="Recall All Observing CAM Drones (C)", bg="#5e3e12", fg="white",
              command=core.release_all).pack(fill="x", padx=20, pady=6)

    # Gazebo JungleVision Camera Feed Switcher
    f_cam = tk.Frame(root, bg="#111a16")
    f_cam.pack(pady=6)
    tk.Label(f_cam, text="Gazebo JungleVision Feed:", bg="#111a16", fg="#e6f2ec").pack(side="left", padx=4)
    cam_var = tk.StringVar(value=cfg["cam_drones"][0])
    cam_box = ttk.Combobox(f_cam, textvariable=cam_var, values=cfg["cam_drones"], state="readonly", width=10)
    cam_box.pack(side="left", padx=4)
    cam_box.bind("<<ComboboxSelected>>", lambda _e: tx.select_cam(cam_var.get()))

    # Speed slider
    f_spd = tk.Frame(root, bg="#111a16")
    f_spd.pack(fill="x", padx=24, pady=6)
    tk.Label(f_spd, text="Speed (m/s)", bg="#111a16", fg="#9cb5a8").pack(side="left")
    tk.Scale(f_spd, from_=0.3, to=2.2, resolution=0.1, orient="horizontal", bg="#111a16",
             fg="#e6f2ec", highlightthickness=0,
             command=lambda v: core.set_speed(float(v))).pack(side="left", fill="x", expand=True, padx=8)

    # Latest vision event
    tk.Label(root, textvariable=event_var, bg="#182620", fg="#facc15", wraplength=390,
             justify="left", pady=6, padx=6).pack(fill="x", padx=12, pady=(8, 4))

    # Keyboard bindings right on the control panel window
    kmap = {
        "w": (1, 0, 0, 0), "s": (-1, 0, 0, 0), "a": (0, 1, 0, 0), "d": (0, -1, 0, 0),
        "u": (0, 0, 1, 0), "h": (0, 0, -1, 0), "q": (0, 0, 0, 1), "e": (0, 0, 0, -1),
    }

    def on_key(ev):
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
        elif k == "1":
            core.set_formation("delta")
        elif k == "2":
            core.set_formation("v_arrow")
        elif k == "3":
            core.set_formation("grid")
        elif k == "4":
            core.set_formation("ring")

    root.bind("<KeyPress>", on_key)

    def refresh():
        snap = core.get_snapshot()
        lp = snap["drones"][0]
        status_var.set(
            f"Mode: {snap['mode'].upper()} | Form: {snap['formation']} | "
            f"Obs: {snap['counts']['observing']}/10 | Animals: {snap['counts']['spotted_animals']}/10"
        )
        leader_var.set(f"Leader: ({lp['x']:+.2f}, {lp['y']:+.2f}, {lp['z']:.2f}) m")
        if snap["events"]:
            ev = snap["events"][0]
            event_var.set(f"[{ev['ts']}] {ev['text']}")
        root.after(200, refresh)

    def on_close():
        stop_ev.set()
        tx.send_commands([(0.0, 0.0, 0.0, 0.0)] * core.n)
        tx.set_enabled(False)
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_close)
    refresh()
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
