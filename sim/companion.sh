#!/usr/bin/env bash
# ./companion.sh         sim
# ./companion.sh pi      real hardware
# ./companion.sh shell   second terminal in the running container
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")"

if [[ "${1:-}" == "shell" ]]; then
	exec docker exec -it kilo bash /kilo_entrypoint.sh bash
fi

files=(-f compose.yaml)

if [[ "${1:-}" == "pi" ]]; then
	files+=(-f compose.pi.yaml)
fi

exec docker compose --env-file versions.env "${files[@]}" run --rm --build --name kilo companion \
	bash -c 'MicroXRCEAgent $AGENT_ARGS > /tmp/agent.log 2>&1 &
		colcon build --symlink-install && source install/setup.bash &&
		exec ros2 launch kilo_bringup kilo.launch.py config:=$KILO_CONFIG'
