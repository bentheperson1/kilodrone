# Kilo sim

PX4 SITL + Gazebo run in WSL (Ubuntu 24.04). The companion container (ROS 2 Jazzy,
XRCE-DDS agent, px4_msgs, MAVSDK) is the same one the Pi runs.

## New Windows machine

PowerShell:

    wsl --install -d Ubuntu-24.04

Ubuntu:

    git clone https://github.com/bentheperson1/kilodrone.git ~/kilodrone
    ~/kilodrone/sim/setup.sh

Then `wsl --shutdown` in PowerShell and reopen Ubuntu.

## Daily use

    ./sim/px4.sh               # terminal 1
    ./sim/companion.sh         # terminal 2
    ./sim/companion.sh shell   # terminal 3, then: ros2 topic list

You should see `/fmu/...` topics and `/kilo/telemetry`. Agent output is in `/tmp/agent.log`.

## Updating

`git pull`, then rerun `setup.sh`. Versions are pinned in `versions.env`;
keep `PX4_VERSION` and `PX4_MSGS_BRANCH` on the same release.

## On the Pi

    sudo apt install docker.io docker-compose-v2 docker-buildx
    sudo ./sim/companion.sh pi

Wire a second serial link for XRCE-DDS (for example TELEM2), set `UXRCE_DDS_CFG`
and that port's baud rate in PX4, and check the device names in `compose.pi.yaml`.
