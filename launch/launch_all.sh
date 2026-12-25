#!/usr/bin/env bash
# Single-command launcher mirroring unit0_description:
# Starts Gazebo Harmonic (with docked JungleRawCamera + JungleVision panes),
# the OpenCV Vision Bridge, and the native desktop Control Panel together.
set -euo pipefail

REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GZ_SIM_RESOURCE_PATH="${REPO_ROOT}/models:${GZ_SIM_RESOURCE_PATH:-}"
export PYTHONPATH="${REPO_ROOT}:${PYTHONPATH:-}"

echo "Starting 20-Drone ESP32-S3 Jungle Swarm..."
echo "  1) Gazebo Harmonic 3D View + docked Raw & OpenCV camera feeds"
echo "  2) OpenCV Vision Bridge -> /jungle_swarm/cv_annotated"
echo "  3) Native Control Panel (W/A/S/D/U/H, Q/E, Space, T/L/R/C, 1-4)"
echo "Tip: if WSLg shows a black viewport, run: LIBGL_ALWAYS_SOFTWARE=1 ./launch/launch_all.sh"
echo ""

PIDS=()
cleanup() {
  echo ""
  echo "Stopping Jungle Swarm processes..."
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
}
trap cleanup EXIT INT TERM

gz sim -r "${REPO_ROOT}/worlds/esp32_jungle_swarm_20.sdf" &
PIDS+=($!)

sleep 2
python3 "${REPO_ROOT}/jungle_swarm/gz_vision_bridge.py" &
PIDS+=($!)

sleep 1
python3 "${REPO_ROOT}/jungle_swarm/teleop_panel.py" "$@"
