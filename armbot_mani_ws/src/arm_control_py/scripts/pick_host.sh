#!/bin/bash
# `pick` — run cube picking with one command (on the robot PC, outside docker).
#
# The container is recreated from the image at every boot (armbot.service ->
# run.sh), which throws away code changed inside it. The real code lives here,
# in ~/armbot_docker/armbot_mani_ws/src (git repo). So this script:
#   1. copies arm_control_py and moveit_config from here into the container (unless the container
#      already mounts this folder),
#   2. runs scripts/pick_cubes.sh inside the container: builds (~6 s), then
#      MoveIt + server + client, first pick starts automatically,
#      ENTER = another, Ctrl+C = stop.
# Extra arguments go to the client, e.g.:  pick -p detect_only:=true

set -euo pipefail
C=armbot_mani_container
HOST_SRC=~/armbot_docker/armbot_mani_ws/src
WS=/home/armbot/armbot_mani_ws

if ! docker ps --format '{{.Names}}' | grep -qx "$C"; then
    echo "❌ Container $C is not running (sudo systemctl start armbot, or ~/armbot_docker/run.sh)"
    exit 1
fi

if docker inspect "$C" --format '{{range .Mounts}}{{.Destination}} {{end}}' | grep -q "$WS/src"; then
    echo "📂 Code is mounted from $HOST_SRC"
else
    for pkg in arm_control_py moveit_config; do
        echo "📂 Copying $pkg from $HOST_SRC into the container..."
        docker exec "$C" rm -rf "$WS/src/$pkg"
        docker cp "$HOST_SRC/$pkg" "$C:$WS/src/$pkg"
        docker exec -u 0 "$C" chown -R armbot:armbot "$WS/src/$pkg"
    done
fi

exec docker exec -it "$C" bash "$WS/src/arm_control_py/scripts/pick_cubes.sh" "$@"
