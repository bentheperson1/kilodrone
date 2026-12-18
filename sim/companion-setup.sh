#!/usr/bin/env bash
# installs the companion stack natively: ros 2, xrce-dds agent, px4_msgs, mavsdk
# setup.sh calls this for wsl, run it directly on the pi
set -euo pipefail

sim_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$sim_dir/versions.env"

msgs_dir="${PX4_MSGS_DIR:-$HOME/px4_ws}"
stamp_dir="$HOME/.cache/kilo"

if ! grep -q 'VERSION_ID="24.04"' /etc/os-release; then
	echo "run this in Ubuntu 24.04 (ros 2 $ROS_DISTRO is built for it)"
	exit 1
fi

mkdir -p "$stamp_dir"

# ros 2 apt source
if ! dpkg -s ros2-apt-source &> /dev/null; then
	sudo apt-get update
	sudo apt-get install -y software-properties-common curl
	sudo add-apt-repository -y universe

	ros_apt_version="$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F\" '{print $4}')" || true
	ubuntu_codename="$(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")"

	if [[ -z "$ros_apt_version" ]]; then
		echo "couldn't look up the ros-apt-source release (github api rate limit?), try again in a bit"
		exit 1
	fi

	curl -fL -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ros_apt_version}/ros2-apt-source_${ros_apt_version}.${ubuntu_codename}_all.deb"
	sudo dpkg -i /tmp/ros2-apt-source.deb
fi

sudo apt-get update
sudo apt-get install -y build-essential cmake git python3-pip python3-serial ros-dev-tools "ros-${ROS_DISTRO}-ros-base"

pip3 install --user --break-system-packages "mavsdk==${MAVSDK_VERSION}" watchfiles

# dds agent: bridges px4 to ros 2
if [[ "$(cat "$stamp_dir/xrce_agent" 2> /dev/null)" != "$XRCE_AGENT_VERSION" ]]; then
	agent_src="$(mktemp -d)"

	git clone --depth 1 -b "$XRCE_AGENT_VERSION" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "$agent_src"
	cmake -S "$agent_src" -B "$agent_src/build"
	cmake --build "$agent_src/build" -j2
	sudo cmake --install "$agent_src/build"
	sudo ldconfig
	rm -rf "$agent_src"

	echo "$XRCE_AGENT_VERSION" > "$stamp_dir/xrce_agent"
fi

# px4_msgs matching the firmware
if [[ "$(cat "$stamp_dir/px4_msgs" 2> /dev/null)" != "$PX4_MSGS_BRANCH" ]]; then
	rm -rf "$msgs_dir"
	git clone --depth 1 -b "$PX4_MSGS_BRANCH" https://github.com/PX4/px4_msgs.git "$msgs_dir/src/px4_msgs"

	# ros setup files reference unset variables, so nounset has to be off while sourcing
	(
		set +u
		source "/opt/ros/$ROS_DISTRO/setup.bash"
		cd "$msgs_dir"
		colcon build
	)

	echo "$PX4_MSGS_BRANCH" > "$stamp_dir/px4_msgs"
fi

# serial access for the flight controller (needed on the pi, and for usbipd in wsl)
sudo usermod -aG dialout "$USER"

echo "companion stack installed. log out and back in (or wsl --shutdown) for the dialout group to apply"