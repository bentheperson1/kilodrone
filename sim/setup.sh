#!/usr/bin/env bash
# one-time (and after version bumps) setup inside WSL Ubuntu 24.04
set -euo pipefail

sim_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$sim_dir/versions.env"
px4_dir="${PX4_DIR:-$HOME/PX4-Autopilot}"

if ! grep -q 'VERSION_ID="24.04"' /etc/os-release; then
	echo "run this in Ubuntu 24.04 (wsl --install -d Ubuntu-24.04)"
	exit 1
fi

if [[ "$sim_dir" == /mnt/* ]]; then
	echo "clone the repo into your linux home folder, not under /mnt"
	exit 1
fi

sudo apt-get update
sudo apt-get install -y git curl docker.io docker-compose-v2 docker-buildx
sudo usermod -aG docker "$USER"

if [[ ! -d "$px4_dir/.git" ]]; then
	git clone --recursive --branch "$PX4_VERSION" https://github.com/PX4/PX4-Autopilot.git "$px4_dir"
else
	git -C "$px4_dir" fetch --tags
	git -C "$px4_dir" checkout "$PX4_VERSION"
	git -C "$px4_dir" submodule sync --recursive
	git -C "$px4_dir" submodule update --init --recursive
fi

bash "$px4_dir/Tools/setup/ubuntu.sh" --no-nuttx

echo "done. run 'wsl --shutdown' in powershell, then reopen ubuntu"
