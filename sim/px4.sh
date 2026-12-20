#!/usr/bin/env bash
# PX4 SITL + Gazebo
set -euo pipefail

SIM_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SIM_DIR/versions.env"

PX4_ROOT="${PX4_DIR:-$HOME/PX4-Autopilot}"
WORLD_SRC="$SIM_DIR/worlds/drop_test.sdf"

# Symlink your external world into PX4's worlds folder so gz_env.sh finds it
ln -sf "$WORLD_SRC" "$PX4_ROOT/Tools/simulation/gz/worlds/drop_test.sdf"

cd "$PX4_ROOT"
PX4_GZ_WORLD=drop_test \
PX4_GZ_MODEL_POSE="0,0,25,0,0,0" \
make px4_sitl gz_x500
