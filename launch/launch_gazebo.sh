#!/usr/bin/env bash
set -euo pipefail
REPO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
export GZ_SIM_RESOURCE_PATH="${REPO_ROOT}/models:${GZ_SIM_RESOURCE_PATH:-}"
exec gz sim -r "${REPO_ROOT}/worlds/esp32_jungle_swarm_20.sdf"
