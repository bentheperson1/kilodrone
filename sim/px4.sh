#!/usr/bin/env bash
# PX4 SITL + Gazebo
set -euo pipefail

source "$(dirname "${BASH_SOURCE[0]}")/versions.env"
cd "${PX4_DIR:-$HOME/PX4-Autopilot}"
exec make px4_sitl "$PX4_MODEL"
