#!/usr/bin/env bash
source "/opt/ros/$ROS_DISTRO/setup.bash"
source /opt/px4_ws/install/setup.bash

if [[ -f /ws/install/setup.bash ]]; then
	source /ws/install/setup.bash
fi

exec "$@"
