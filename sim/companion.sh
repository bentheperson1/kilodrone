#!/usr/bin/env bash
# ./companion.sh         sim
# ./companion.sh pi      real hardware
# ./companion.sh shell   second terminal with the companion environment
set -euo pipefail

sim_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ws_dir="$sim_dir/../drone_ws"
px4_ws_dir="$HOME/px4_ws"

if [[ "${1:-}" == "shell" ]]; then
	exec bash --rcfile "$sim_dir/shell.rc"
fi

kilo_config="sim.yaml"
agent_args=(udp4 -p 8888)

if [[ "${1:-}" == "pi" ]]; then
	# ttyUSB0 = mavlink (see kilo.yaml), ttyUSB1 = xrce-dds
	kilo_config="kilo.yaml"
	agent_args=(serial --dev /dev/ttyUSB1 -b 921600)
fi

# ros setup files reference unset variables, so nounset has to be off while sourcing
set +u
source "$sim_dir/env.sh"
if [[ -f "$px4_ws_dir/install/setup.bash" ]]; then
	source "$px4_ws_dir/install/setup.bash"
fi
set -u

MicroXRCEAgent "${agent_args[@]}" > /tmp/agent.log 2>&1 &
agent_pid=$!
trap 'kill "$agent_pid" 2> /dev/null || true' EXIT

sleep 1

if ! kill -0 "$agent_pid" 2> /dev/null; then
	echo "xrce agent failed to start, see /tmp/agent.log"
	exit 1
fi

cd "$ws_dir"
colcon build --symlink-install

set +u
source install/setup.bash
set -u

ros2 launch kilo_bringup kilo.launch.py config:="$kilo_config"
