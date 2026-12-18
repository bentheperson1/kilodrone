#!/usr/bin/env bash
# source this for the companion environment (replaces the old container entrypoint)
# ros is only sourced here, never in .bashrc, so it can't interfere with px4 builds

if [[ "${BASH_SOURCE[0]}" == "$0" ]]; then
	echo "this file has to be sourced: source sim/env.sh"
	exit 1
fi

env_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$env_dir/versions.env"

msgs_setup="${PX4_MSGS_DIR:-$HOME/px4_ws}/install/setup.bash"

if [[ ! -f "/opt/ros/$ROS_DISTRO/setup.bash" || ! -f "$msgs_setup" ]]; then
	echo "companion stack not installed, run sim/setup.sh (or sim/companion-setup.sh on the pi) first"
	return 1
fi

source "/opt/ros/$ROS_DISTRO/setup.bash"
source "$msgs_setup"

if [[ -f "$env_dir/../drone_ws/install/setup.bash" ]]; then
	source "$env_dir/../drone_ws/install/setup.bash"
fi

return 0