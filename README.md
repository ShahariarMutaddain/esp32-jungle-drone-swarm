# ESP32-S3 20-Drone Jungle Swarm (Gazebo Harmonic + Native Camera Feeds + OpenCV Vision)

Standalone **Gazebo Harmonic (`gz-sim8`)** simulation and control system for a **20-drone fleet** (10 standard **ESP32-S3-DevKitC-1 N16R8** + 10 **ESP32-S3-CAM N16R8** with forward **OV2640** cameras, 720 7×20 mm motors, bare BD135 transistors, FL/RR=CW, FR/RL=CCW) operating in a dense tropical jungle with **10 animals** and **autonomous single-CAM observation lock-on**.

Structured as a clean standalone repository mirroring [unit0_description](https://github.com/ShahariarMutaddain/unit0_description) (no web dashboard, no mixed CAD/STEP repo clutter):
- **Live camera feeds right inside the Gazebo window** (`JungleRawCamera` + `JungleVision`) **and** an embedded live `320×240` preview inside the Control Panel dropdown (`cam_00`..`cam_09`, switches instantaneously with cached frames + header timestamps)
- **Animals placed deep in the jungle (`9.6–16.8 m`)** with 52 trees out to 22 m — all 20 drones stay cleanly in formation on takeoff until you fly out to explore
- **Fixed CAM Recall (`RECALLING` state + 25 s per-animal cooldown + boosted 3.4 m/s return)** — recalled drones zip straight back to their formation slot without immediately re-locking onto the same animal
- **WSL2 FPS optimizations**: `4 Hz` cameras, shadows disabled, active-camera-first OpenCV processing (~70% lower CPU)
- **Separate standalone OpenCV viewer** (`./launch/launch_viewer.sh --grid` for 2×5 mosaic of all 10 CAMs, or `--cam cam_03` single view)

## Quick Start (WSL2 Ubuntu 24.04 + Gazebo Harmonic)
```bash
sudo apt update
sudo apt install -y git python3-numpy python3-opencv python3-tk python3-gz-transport13 python3-gz-msgs10

cd ~
git clone https://github.com/ShahariarMutaddain/esp32-jungle-drone-swarm.git
cd ~/esp32-jungle-drone-swarm
chmod +x launch/*.sh

# Single command: Gazebo Harmonic (w/ docked camera panes) + OpenCV Vision Bridge + Control Panel
./launch/launch_all.sh
```
See [RUN_GUIDE.md](RUN_GUIDE.md) for the split 3-terminal workflow, controls, topic checks, and WSLg troubleshooting.

## Controls
| Key / Button | Action |
|---|---|
| `t` | Arm & auto-takeoff all 20 drones to 1.35 m |
| `l` | Auto-land gently & disarm |
| `w` / `s` | Forward (`+X`) / Back (`-X`) |
| `a` / `d` | Left (`+Y`) / Right (`-Y`) |
| `u` / `h` | Lift (`+Z`) / Down (`-Z`) |
| `q` / `e` | Yaw Left / Right (rotates entire swarm) |
| `Space` | Hover / Brake |
| `1` / `2` / `3` / `4` | Delta / V-Arrow / 4×5 Grid / Double 3D Ring |
| `c` | Recall all observing CAM drones back to swarm |
| `n` / `p` (or dropdown) | Switch which CAM drone feeds Gazebo's `JungleVision` pane |
| `r` | Return swarm to launch clearing |

## Verification
```bash
python3 -m unittest discover -s test -v
```
All 4 test modules mirror `unit0_description/test/`:
- `test/test_gazebo_gui_layout.py` — validates `MinimalScene -> GzSceneManager -> InteractiveViewControl` order and docked `JungleRawCamera` + `JungleVision` panes
- `test/test_world_geometry.py` — validates 10 STD + 10 CAM drones, 20 unique namespaces, 80 CW/CCW motor plugins, 10 OV2640 cameras, and 10 animals
- `test/test_vision_detector.py` — verifies 10/10 species recognized from pixels and zero tree-trunk false positives
- `test/test_swarm_observation.py` — verifies takeoff, `w/a/s/d` flight, single-CAM animal dispatch, staying locked to observe when fleet leaves, and recall
