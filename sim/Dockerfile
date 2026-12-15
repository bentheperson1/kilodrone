ARG ROS_DISTRO=jazzy
FROM ros:${ROS_DISTRO}-ros-base

ARG PX4_MSGS_BRANCH
ARG XRCE_AGENT_VERSION
ARG MAVSDK_VERSION

RUN apt-get update && apt-get install -y build-essential cmake git python3-pip python3-serial \
	&& rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir --break-system-packages "mavsdk==${MAVSDK_VERSION}" watchfiles

# DDS agent: bridges PX4 to ROS 2
RUN git clone --depth 1 -b "${XRCE_AGENT_VERSION}" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/agent \
	&& cmake -S /tmp/agent -B /tmp/agent/build \
	&& cmake --build /tmp/agent/build -j2 \
	&& cmake --install /tmp/agent/build \
	&& ldconfig && rm -rf /tmp/agent

# px4_msgs matching the firmware
RUN git clone --depth 1 -b "${PX4_MSGS_BRANCH}" https://github.com/PX4/px4_msgs.git /opt/px4_ws/src/px4_msgs \
	&& cd /opt/px4_ws && . "/opt/ros/${ROS_DISTRO}/setup.sh" && colcon build

COPY entrypoint.sh /kilo_entrypoint.sh
ENTRYPOINT ["bash", "/kilo_entrypoint.sh"]
WORKDIR /ws
CMD ["bash"]
