# ESP32-S3 20-Drone Jungle Swarm (Gazebo Harmonic + Native Camera Feeds + OpenCV Vision)

Standalone **Gazebo Harmonic (`gz-sim8`)** simulation and control system for a **20-drone fleet** operating in a dense tropical jungle:
- **10 Standard (non-CAM) drones** (`drone_00`..`drone_09`): ESP32-S3-DevKitC-1 N16R8, 720 (7×20 mm) coreless motors, 4 bare BD135 TO-126 transistors, MPU6050, 1S LiPo (`59.78 g` modeled AUW). `drone_00` carries a gold leader beacon.
- **10 CAM drones** (`cam_00`..`cam_09`): ESP32-S3 N16R8 CAM module with forward **OV2640 66° FOV camera**, microSD slot, flash LED, 720 motors, 4 bare BD135 transistors, MPU6050, 1S LiPo (`62.32 g` modeled AUW).
- **Motor spin convention**: Front-Left (`FL`) & Rear-Right (`RR`) = **CW**; Front-Right (`FR`) & Rear-Left (`RL`) = **CCW**.

Structured as a clean standalone repository mirroring [unit0_description](https://github.com/ShahariarMutaddain/unit0_description) (no web dashboard, no CAD/STEP repo clutter).

---

## Visual Gallery

### Non-CAM Unit (Standard `esp32_s3_drone`, 59.78 g) vs CAM Unit (`esp32_s3_cam_drone`, 62.32 g)

| Non-CAM Drone Assembly (Iso) | CAM Drone Assembly (Iso) |
| :---: | :---: |
| ![Standard Non-CAM Drone Iso](images/std_drone_iso.png) | ![CAM Drone Iso](images/cam_drone_iso.png) |

| Non-CAM Drone (Top View) | CAM Drone (Top View) | CAM Drone (Front — Unobstructed OV2640 Lens) |
| :---: | :---: | :---: |
| ![Standard Non-CAM Drone Top](images/std_drone_top.png) | ![CAM Drone Top](images/cam_drone_top.png) | ![CAM Drone Front](images/cam_drone_front.png) |

### Standalone Board Modules

| Non-CAM Module: ESP32-S3-DevKitC-1 N16R8 | CAM Module: ESP32-S3 N16R8 CAM + OV2640 (51 × 28 mm) |
| :---: | :---: |
| ![Standard ESP32-S3-DevKitC-1 Module](images/std_module_iso.png) | ![ESP32-S3-CAM Module with OV2640](images/cam_module_iso.png) |

### Deep Jungle World Layout & OpenCV Detection Preview

| 20-Drone Deep Jungle World (52 Trees, 10 Animals at 9.6–16.8 m) | OpenCV Pixel Detection Preview (Tree Trunks Filtered) |
| :---: | :---: |
| ![Deep Jungle World Map](images/jungle_world_map.png) | ![OpenCV Animal Detection Preview](images/cv_preview_animals.jpg) |

---

## Key Features
- **Live camera feeds docked right inside the Gazebo window**: `JungleRawCamera` (`/cam_00/camera/image_raw` with topic dropdown) and `JungleVision` (`/jungle_swarm/cv_annotated` showing live OpenCV detections).
- **Embedded live CAM preview in the Control Panel** (`teleop_panel.py`): native `tkinter` preview (`320×240` PPM, no Pillow dependency) that switches instantaneously across `cam_00`..`cam_09` and mirrors the selection to Gazebo's `JungleVision` pane.
- **Deep jungle animal placement (`9.6–16.8 m`)**: all 20 drones stay cleanly in formation on takeoff until you fly out to explore.
- **Autonomous single-CAM observation + reliable recall**: when a CAM drone spots an unclaimed animal, the nearest free CAM drone flies to a `1.65 m` standoff and stays locked on target while the other 19 keep following your commands. Pressing `c` triggers the **`RECALLING`** state (25 s per-animal cooldown + boosted `3.4 m/s` return gain) so recalled drones fly straight back to their formation slot without re-locking.
- **WSL2 FPS optimizations**: `4 Hz` cameras, shadows disabled, `max_step_size = 0.004`, full-rate OpenCV on the active camera only (~70% lower background CPU load).

---

## Lighter Skeletonized Chassis Option (`cad_lite/`)

Both variants now include a **drop-in lighter chassis option** (originals in `models/` are untouched):
- **Non-CAM (Standard)**: `16.68 g -> 8.86 g` (**−7.82 g / −46.9%** PLA) — 0 interferences, watertight STLs
- **CAM (`OV2640`)**: `16.72 g -> 8.96 g` (**−7.75 g / −46.4%** PLA) — 0 interferences, watertight STLs

See **[cad_lite/README.md](cad_lite/README.md)** for full details, print notes, STEP assemblies, and slicer-ready millimeter STLs.

| Non-CAM Lite Chassis (Top) | CAM Lite Chassis (Iso) | Full CAM Lite Assembly |
| :---: | :---: | :---: |
| ![Non-CAM Lite Top](images/chassis_lite_top.png) | ![CAM Lite Iso](images/chassis_cam_lite_iso.png) | ![CAM Lite Assembly](images/cam_drone_lite_iso.png) |

---

## Single-Unit Build (Non-CAM & CAM) & Circuit Diagram

Want to build and test **just one physical drone** — either the **standard non-CAM unit** (`ESP32-S3-DevKitC-1 N16R8`) or the **CAM unit** (`ESP32-S3 N16R8 CAM + OV2640`)? See the dedicated **[single_unit/README.md](single_unit/README.md)** guide for BOM, pinout comparison, Mermaid diagrams, Arduino IDE settings, and props-off bench-test commands.

![Single-Unit Circuit Diagrams for Non-CAM and CAM Variants](images/single_unit_circuit_diagram.png)

- **Non-CAM firmware**: `single_unit/esp32_s3_std_single_unit/esp32_s3_std_single_unit.ino` (GPIO 4/5/6/7 PWMs, MPU6050 on SDA=8/SCL=9, 250 Hz complementary filter + PD stabilizer, Serial arm/disarm/bench-test)
- **CAM firmware**: `single_unit/esp32_s3_cam_single_unit/esp32_s3_cam_single_unit.ino` (remapped GPIO 1/2/41/42 PWMs, MPU6050 on SDA=38/SCL=39, OV2640 QVGA RGB565 in OPI PSRAM, starter color-blob JSON output — verify exact board pinout before wiring!)

### Quick Connection Summary (Which Wire Goes Where)
| Connection | Non-CAM Unit (`DevKitC-1 N16R8`) | CAM Unit (`N16R8 CAM + OV2640`, provisional) |
| --- | --- | --- |
| **FL Motor (CW)** | `GPIO 4` → `180 Ω` → `BD135 #1 Pin 3 (B)` (`10 kΩ` → `GND`); `Pin 1 (E)` → `GND`; `Pin 2 (C)` → Motor `(−)` + `1N5819 anode` | Same driver, driven by **`GPIO 1`** |
| **FR Motor (CCW)** | `GPIO 5` → `180 Ω` → `BD135 #2 Pin 3 (B)` (`10 kΩ` → `GND`); `Pin 1 (E)` → `GND`; `Pin 2 (C)` → Motor `(−)` + `1N5819 anode` | Same driver, driven by **`GPIO 2`** |
| **RL Motor (CCW)** | `GPIO 6` → `180 Ω` → `BD135 #3 Pin 3 (B)` (`10 kΩ` → `GND`); `Pin 1 (E)` → `GND`; `Pin 2 (C)` → Motor `(−)` + `1N5819 anode` | Same driver, driven by **`GPIO 41`** |
| **RR Motor (CW)** | `GPIO 7` → `180 Ω` → `BD135 #4 Pin 3 (B)` (`10 kΩ` → `GND`); `Pin 1 (E)` → `GND`; `Pin 2 (C)` → Motor `(−)` + `1N5819 anode` | Same driver, driven by **`GPIO 42`** |
| **All 4 Motors `(+)` & `1N5819` cathode (stripe)** | `1S LiPo VBAT+` (+ `470 µF` bulk cap to `GND`) | `1S LiPo VBAT+` (+ `470 µF` bulk cap to `GND`) |
| **MPU6050 `VCC / GND`** | `3V3` / `GND` | `3V3` / `GND` |
| **MPU6050 `SDA / SCL`** | `GPIO 8` / `GPIO 9` | **`GPIO 38` / `GPIO 39`** |
| **OV2640 Camera Bus** | *(none)* | `GPIO 4–18` (reserved — do not attach motors/I2C) |
| **OPI PSRAM (Never Use)** | `GPIO 35, 36, 37` | `GPIO 35, 36, 37` |

*See [single_unit/README.md](single_unit/README.md) for the complete line-by-line connection tables, BD135 TO-126 pinout (`1=E, 2=C, 3=B`), power-rail caution (never wire raw 4.2 V LiPo to `3V3`), and pre-power continuity checklist.*

---

## Repository File Descriptions

### Top-Level Files
| File | Description |
| --- | --- |
| `README.md` | Project overview, visual gallery (CAM and non-CAM units), file descriptions, quick start, and control table. |
| `RUN_GUIDE.md` | Detailed WSL2 Ubuntu 24.04 + Gazebo Harmonic setup, single-command vs 3-terminal runs, topic checks, and WSLg troubleshooting. |
| `.gitignore` | Excludes Python bytecode caches (`__pycache__`, `*.pyc`), pytest cache, and logs. |
| `LICENSE` | MIT License (`Copyright (c) 2026 Shahariar Mutaddain`). |

### `jungle_swarm/` — Modular Control & Vision Package
| File | Description |
| --- | --- |
| `jungle_swarm/__init__.py` | Package marker enabling `python3 -m jungle_swarm.<module>` imports. |
| `jungle_swarm/swarm_core.py` | Core 20-drone leader-follower controller: 4 formations (`delta`, `v_arrow`, `grid`, `ring`), pairwise separation, 52-tree collision avoidance, FOV + tree-occlusion sighting check, single-CAM observation dispatch, `RECALLING` state, and 25 s per-animal cooldown. |
| `jungle_swarm/vision_detector.py` | Real OpenCV pixel classifier (HSV segmentation, horizontal stripe merging for tigers/zebras, bear vertical-trunk rejection filter, pinhole range estimation), HUD bounding-box drawer, and synthetic perspective camera renderer for offline verification. |
| `jungle_swarm/gz_vision_bridge.py` | Gazebo Harmonic vision node: subscribes to all 10 `/cam_XX/camera/image_raw` topics and `/jungle_swarm/active_cam`, caches latest frames for instant camera switching, runs full-rate OpenCV only on the active camera, stamps `header.stamp`/`frame_id`, and publishes `/jungle_swarm/cv_annotated` and `/jungle_swarm/detections` JSON. |
| `jungle_swarm/teleop_panel.py` | Native desktop `tkinter` Control Panel (no web browser): embedded live `320×240` camera preview, `cam_00`..`cam_09` selector (syncs panel + Gazebo `JungleVision` pane with staggered DDS retries), clickable + keyboard `w/a/s/d/u/h/q/e/Space/t/l/r/c/1-4/n/p` controls, speed slider, and live `Obs`/`Ret`/sighting status bar. Auto-falls back to `teleop_control.py` when headless. |
| `jungle_swarm/teleop_control.py` | Standalone terminal keyboard controller (zero GUI deps, works over SSH) plus `GzSwarmTransport` (`gz.transport13` wrapper publishing all 20 `/<name>/cmd_vel`, `/<name>/enable`, and `/jungle_swarm/active_cam` topics). |
| `jungle_swarm/cam_feed_viewer.py` | Optional standalone OpenCV desktop viewer: `--grid` renders a 2×5 live mosaic of all 10 CAM drones; `--cam cam_03` shows one enlarged annotated feed (`n`/`p` switch, `g` toggles grid). |

### `launch/` — Shell Launchers
| File | Description |
| --- | --- |
| `launch/launch_all.sh` | Single-command launcher starting Gazebo Harmonic (with docked camera panes), `gz_vision_bridge.py`, and `teleop_panel.py` together with clean `Ctrl-C` teardown. |
| `launch/launch_gazebo.sh` | Standalone launcher for `worlds/esp32_jungle_swarm_20.sdf` with `GZ_SIM_RESOURCE_PATH` configured. |
| `launch/launch_vision.sh` | Standalone launcher for `jungle_swarm/gz_vision_bridge.py`. |
| `launch/launch_control.sh` | Standalone launcher for `jungle_swarm/teleop_panel.py` (pass `--cli` for terminal-only mode). |
| `launch/launch_viewer.sh` | Standalone launcher for `jungle_swarm/cam_feed_viewer.py` (pass `--grid` or `--cam cam_XX`). |

### `scripts/` & `config/` — World Generator & Single Source of Truth
| File | Description |
| --- | --- |
| `scripts/generate_jungle_world.py` | Self-contained generator producing `models/esp32_s3_drone/model.*`, `models/esp32_s3_cam_drone/model.*`, `worlds/esp32_jungle_swarm_20.sdf` (including docked `ImageDisplay` GUI panes), and `config/jungle_config.json`. |
| `config/jungle_config.json` | Single source of truth consumed by every node and test: drone names, 4 formations, 52 trees, 10 deep-jungle animal positions, camera FOV/range/cooldown, and safety parameters. |
| `config/cad_metadata.json` | Exported mass, CoM, inertia tensors, component offsets, and rotor axes for the standard non-CAM drone (59.78 g). |
| `config/cam_cad_metadata.json` | Exported mass, CoM, inertia tensors, component offsets, rotor axes, and OV2640 lens pose for the CAM drone (62.32 g). |

### `worlds/` & `models/` — Gazebo Harmonic Assets
| Path | Description |
| --- | --- |
| `worlds/esp32_jungle_swarm_20.sdf` | Complete 20-drone Jungle world (10 STD + 10 CAM, 80 CW/CCW motor plugins, 10 `4 Hz` OV2640 cameras, 52 trees, 30 bushes/rocks, 10 animals, shadows off) with embedded `JungleRawCamera` and `JungleVision` `ImageDisplay` panes. |
| `models/esp32_s3_drone/` | Standalone standard non-CAM drone model (`model.config`, `model.sdf`, and meter-scaled `meshes/*.stl`). |
| `models/esp32_s3_cam_drone/` | Standalone CAM drone model (`model.config`, `model.sdf`, and meter-scaled `meshes/*.stl` including `chassis_cam.stl` and `esp32_s3_cam_module.stl`). |

### `cad_lite/` — Lighter Skeletonized Chassis Options (Non-CAM & CAM)
| File | Description |
| --- | --- |
| `cad_lite/README.md` | Mass-savings table (−46.9% / −46.4%), lightening summary, and FDM 3D-printing notes. |
| `cad_lite/step/chassis_lite.step.zip` / `chassis_cam_lite.step.zip` | Zipped STEP files of both lighter skeletonized chassis options (drop-in replacements). |
| `cad_lite/step/esp32_drone_assembly_lite.step.zip` / `esp32_s3_cam_drone_assembly_lite.step.zip` | Zipped full-drone STEP assemblies mounted on the lighter chassis options (0 interferences verified). |
| `cad_lite/stl_print_mm/chassis_lite_print_mm.stl` / `chassis_cam_lite_print_mm.stl` | Millimeter-scale watertight STLs ready for direct 3D-printer slicing. |
| `cad_lite/stl_sim_m/chassis_lite.stl` / `chassis_cam_lite.stl` | Meter-scale watertight STLs for Gazebo/ROS/MuJoCo simulation. |
| `cad_lite/build_lite_chassis.py` | build123d generator script creating both lighter chassis options without altering originals. |
| `cad_lite/lite_chassis_stats.json` | Exact CAD solid volume, PLA mass, and percent reduction metrics. |

### `single_unit/` — Standalone Single-Drone Hardware & Firmware
| File | Description |
| --- | --- |
| `single_unit/README.md` | Full single-unit build guide (non-CAM & CAM): BOM, Mermaid circuit diagrams, pin mapping comparison, BD135 safety caveats, Arduino IDE settings, and bench-test sequence. |
| `single_unit/esp32_s3_std_single_unit/esp32_s3_std_single_unit.ino` | Standalone Arduino flight controller for 1 non-CAM `ESP32-S3-DevKitC-1 N16R8` unit (4× 20 kHz LEDC PWM on GPIO 4–7, MPU6050 on SDA=8/SCL=9, PD attitude stabilizer, Serial test commands). |
| `single_unit/esp32_s3_cam_single_unit/esp32_s3_cam_single_unit.ino` | Standalone Arduino flight + starter vision controller for 1 `ESP32-S3 N16R8 CAM` unit (remapped GPIO 1/2/41/42 PWMs, MPU6050 on SDA=38/SCL=39, OV2640 QVGA capture, JSON color-blob output). |

### `firmware/` — Embedded Vision-Only Starter
| File | Description |
| --- | --- |
| `firmware/esp32_s3_cam_vision/esp32_s3_cam_vision.ino` | Arduino starter sketch for ESP32-S3 N16R8 CAM + OV2640 (QVGA RGB565 in Octal PSRAM, lightweight color-signature detection emitting JSON over Serial for ESP-NOW/UDP relay). |

### `test/` — Automated Verification Suite
| File | Description |
| --- | --- |
| `test/test_gazebo_gui_layout.py` | Verifies `MinimalScene → GzSceneManager → InteractiveViewControl` plugin ordering, `ogre2`, and docked `JungleRawCamera` + `JungleVision` panes. |
| `test/test_world_geometry.py` | Verifies 10 STD + 10 CAM drones, 20 unique namespaces, 80 CW/CCW motor plugins, 10 cameras, all mesh URIs, and that all 10 animals sit ≥ 9.5 m from the origin. |
| `test/test_vision_detector.py` | Verifies 10/10 species detection from raw pixels and confirms tree trunks are not misclassified as bears. |
| `test/test_swarm_observation.py` | Verifies 0 detachments on takeoff, deep-jungle dispatch, stay-to-observe when the fleet moves away, cooldown blocking immediate re-lock, and physical return within 0.55 m of formation slot after recall. |

### `images/` — Visual Documentation Assets
| File | Description |
| --- | --- |
| `images/std_drone_iso.png` / `images/std_drone_top.png` | Isometric and top renders of the standard non-CAM drone (`59.78 g`, bare BD135, 720 motors). |
| `images/std_module_iso.png` | Isometric render of the standalone non-CAM ESP32-S3-DevKitC-1 N16R8 module. |
| `images/cam_drone_iso.png` / `cam_drone_top.png` / `cam_drone_front.png` | Isometric, top, and front renders of the CAM drone (`62.32 g`, forward OV2640 lens between front props). |
| `images/cam_module_iso.png` | Isometric render of the standalone ESP32-S3 N16R8 CAM module with OV2640 lens, FPC ribbon, microSD slot, and flash LED. |
| `images/jungle_world_map.png` | Top-down map of the expanded jungle world generated from `config/jungle_config.json`. |
| `images/cv_preview_animals.jpg` | Annotated OpenCV detection output showing `PARROT`, `ZEBRA`, and `TIGER` locked with tree trunks ignored. |
| `images/single_unit_circuit_diagram.png` | Dual-panel schematic showing exact wiring for the non-CAM unit, zoomed BD135 low-side driver stage (`180 Ω`, `10 kΩ`, `1N5819`, `470 µF`), and CAM unit remapped pinout. |

---

## Quick Start (WSL2 Ubuntu 24.04 + Gazebo Harmonic)
```bash
sudo apt update
sudo apt install -y git python3-numpy python3-opencv python3-tk python3-gz-transport13 python3-gz-msgs10

cd ~
git clone https://github.com/ShahariarMutaddain/esp32-jungle-drone-swarm.git

rm -rf esp32-jungle-drone-swarm && git clone https://github.com/ShahariarMutaddain/esp32-jungle-drone-swarm.git

cd ~/esp32-jungle-drone-swarm
chmod +x launch/*.sh

# Single command: Gazebo Harmonic (w/ docked camera panes) + OpenCV Vision Bridge + Control Panel
./launch/launch_all.sh
```
See [RUN_GUIDE.md](RUN_GUIDE.md) for the split 3-terminal workflow, topic checks, and WSLg troubleshooting.

## Controls
| Key / Button | Action |
| --- | --- |
| `t` | Arm & auto-takeoff all 20 drones to `1.35 m` |
| `l` | Auto-land gently & disarm |
| `w` / `s` | Forward (`+X`) / Back (`-X`) |
| `a` / `d` | Left (`+Y`) / Right (`-Y`) |
| `u` / `h` | Lift (`+Z`) / Down (`-Z`) |
| `q` / `e` | Yaw Left / Right (rotates entire swarm) |
| `Space` | Hover / Brake |
| `1` / `2` / `3` / `4` | Delta / V-Arrow / 4×5 Grid / Double 3D Ring |
| `c` | Recall all observing CAM drones back to swarm (25 s cooldown) |
| `n` / `p` (or dropdown) | Switch active CAM drone feed (Control Panel + Gazebo `JungleVision` pane) |
| `r` | Return swarm to launch clearing |

## Verification
```bash
python3 -m unittest discover -s test -v
```

## License
Released under the [MIT License](LICENSE) — Copyright (c) 2026 Shahariar Mutaddain.
