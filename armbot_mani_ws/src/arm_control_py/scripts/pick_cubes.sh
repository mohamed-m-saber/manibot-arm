#!/bin/bash
# One command for cube picking (runs INSIDE armbot_mani_container):
#   1. MoveIt (moveit_config demo.launch.py)        -> background, log file
#   2. pick-and-place server (ppc_action_server)    -> background, log file
#   3. camera client (ppc_action_client)            -> this terminal, starts the
#      first pick by itself when everything is ready; ENTER = another cycle
# Ctrl+C stops all three.
# Extra arguments go to the client, e.g.:  pick_cubes.sh -p detect_only:=true
#
# Start it with `pick`: on the robot PC (~/armbot_docker/pick.sh copies the code
# in first) or inside the container (alias in the container's ~/.bashrc).

# (no `set -u`: ROS's setup.bash reads unset variables)
WS=/home/armbot/armbot_mani_ws
LOG_DIR=~/pick_logs/$(date +%Y%m%d_%H%M%S)

source /opt/ros/jazzy/setup.bash
# Same middleware/domain as the container's ~/.bashrc (also when started from the
# robot PC via `pick`, where .bashrc is not read), so everything can talk.
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

# Never start a second set: two servers would both drive the servos.
if pgrep -f "lib/arm_control_py/ppc_action_server" >/dev/null \
   || pgrep -f "lib/arm_control_py/ppc_action_client" >/dev/null \
   || pgrep -f "moveit_config demo.launch.py" >/dev/null; then
    echo "❌ MoveIt, the server or the client is already running in this container:"
    ps -eo pid,etime,args | grep -E "ppc_action_|demo.launch" | grep -v grep | cut -c1-120
    echo "   Stop it first (Ctrl+C in its terminal), then run this again."
    exit 1
fi

mkdir -p "$LOG_DIR"

echo "🔨 Building arm_control_py + moveit_config...  (log: $LOG_DIR/build.log)"
if ! (cd "$WS" && colcon build --packages-select arm_control_py moveit_config > "$LOG_DIR/build.log" 2>&1); then
    echo "❌ Build failed:"; tail -20 "$LOG_DIR/build.log"; exit 1
fi
source "$WS/install/setup.bash"

PIDS=()

stop_all() {
    trap - INT TERM EXIT
    echo
    echo "🛑 Stopping server and MoveIt..."
    for pid in "${PIDS[@]}"; do kill -INT -- "-$pid" 2>/dev/null; done
    for _ in $(seq 1 20); do                       # up to 10 s for a clean exit
        alive=0
        for pid in "${PIDS[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1; done
        [ $alive -eq 0 ] && break
        sleep 0.5
    done
    for pid in "${PIDS[@]}"; do kill -KILL -- "-$pid" 2>/dev/null; done
    echo "   Logs: $LOG_DIR"
}
trap stop_all INT TERM EXIT

echo "🚀 Starting MoveIt...            (log: $LOG_DIR/moveit.log)"
setsid ros2 launch moveit_config demo.launch.py > "$LOG_DIR/moveit.log" 2>&1 &
PIDS+=($!)

echo "🚀 Starting pick server...       (log: $LOG_DIR/server.log)"
setsid ros2 run arm_control_py ppc_action_server > "$LOG_DIR/server.log" 2>&1 &
PIDS+=($!)

echo "🚀 Starting camera client — the first pick starts by itself when everything is ready."
echo "   Live view: http://$(hostname -I 2>/dev/null | awk '{print $1}'):8080/"
echo
ros2 run arm_control_py ppc_action_client --ros-args -p auto_start:=true "$@"
