# RUN_GUIDE — ESP32-S3 20-Drone Jungle Swarm (WSL2 Ubuntu 24.04 + Gazebo Harmonic)

## 1. Prerequisites (one-time)
```bash
sudo apt update
sudo apt install -y git python3-numpy python3-opencv python3-tk python3-gz-transport13 python3-gz-msgs10
```
If `gz sim` (Gazebo Harmonic) is not installed yet:
```bash
sudo apt install -y curl lsb-release gnupg
sudo curl https://packages.osrfoundation.org/gazebo.gpg --output /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null
sudo apt update && sudo apt install -y gz-harmonic
```

## 2. Single-Command Run (Recommended)
```bash
cd ~/esp32-jungle-drone-swarm
./launch/launch_all.sh
```
This launches:
1. Gazebo Harmonic (`worlds/esp32_jungle_swarm_20.sdf`) with the **3D View**, docked **`CAM Drone Raw Feed`** (`JungleRawCamera`), and docked **`OpenCV Animal Detection`** (`JungleVision`) panes directly inside the Gazebo window.
2. `jungle_swarm/gz_vision_bridge.py` publishing live OpenCV-annotated images to `/jungle_swarm/cv_annotated`.
3. `jungle_swarm/teleop_panel.py` — native desktop Control Panel window with clickable + keyboard `w/a/s/d/u/h` controls and CAM selector dropdown.

## 3. Split 3-Terminal Run (for Debugging Individual Nodes)
- **Terminal 1 — Gazebo world + embedded camera panes**:
  ```bash
  cd ~/esp32-jungle-drone-swarm && ./launch/launch_gazebo.sh
  ```
- **Terminal 2 — OpenCV Vision Bridge**:
  ```bash
  cd ~/esp32-jungle-drone-swarm && ./launch/launch_vision.sh
  ```
- **Terminal 3 — Control Panel (or `--cli` terminal teleop)**:
  ```bash
  cd ~/esp32-jungle-drone-swarm && ./launch/launch_control.sh
  # or terminal-only:
  cd ~/esp32-jungle-drone-swarm && ./launch/launch_control.sh --cli
  ```

## 4. Topic Checks
```bash
gz topic -l | grep -E "camera/image_raw|cv_annotated|detections|drone_00"
gz topic -i -t /jungle_swarm/cv_annotated
gz topic -e -t /jungle_swarm/detections
```

## 5. Validate SDF & Unit Tests
```bash
cd ~/esp32-jungle-drone-swarm
GZ_SIM_RESOURCE_PATH=$PWD/models gz sdf --check worlds/esp32_jungle_swarm_20.sdf
python3 -m unittest discover -s test -v
```

## 6. WSLg Troubleshooting
- **Black 3D viewport or `ogre2` crash**:
  ```bash
  LIBGL_ALWAYS_SOFTWARE=1 ./launch/launch_all.sh
  ```
- **Low FPS with 10 simultaneous cameras on CPU rendering**:
  Edit `<update_rate>` in `worlds/esp32_jungle_swarm_20.sdf` from `8` to `3`, or change `<shadows>true</shadows>` to `false` (and `<max_step_size>` from `0.003` to `0.004`).
- **Control Panel opens in terminal instead of GUI**:
  Check `echo $DISPLAY` and confirm `python3-tk` is installed. Terminal mode (`--cli`) supports the exact same keys (`w/a/s/d/u/h/q/e/t/l/r/c/1-4/n/p`).
