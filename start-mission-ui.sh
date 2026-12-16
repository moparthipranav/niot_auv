#!/bin/bash
# Start the mission control web UI on this (mission) Jetson, in the background.
# Then open http://<this-jetson-ip>:8080 in a browser on the laptop.
# It keeps running when you close this terminal; stop it with ./start-mission-ui.sh --stop
set -e

CONTAINER_NAME="auv_ros2"
PORT="${PORT:-8080}"
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"
PATTERN="lib/auv_mission_control/mission_control"

if [ "$1" = "--stop" ]; then
    docker exec "$CONTAINER_NAME" pkill -INT -f "$PATTERN" && echo "Mission control stopped." \
        || echo "Mission control was not running."
    exit 0
fi

if ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    bash "$SCRIPT_DIR/start-auv.sh" --detach "$@"
    sleep 2
elif [ "$(docker inspect -f '{{.Config.AttachStdin}}' "$CONTAINER_NAME")" = "true" ]; then
    echo "WARNING: '$CONTAINER_NAME' was started in a terminal by start-auv.sh. Leaving that"
    echo "terminal's shell stops the container, the UI and any mission. For field use, exit it"
    echo "and run this script first; afterwards start-auv.sh opens extra shells safely."
    echo
fi

if ! docker exec "$CONTAINER_NAME" test -x "/ws/install/auv_mission_control/$PATTERN"; then
    echo "auv_mission_control is not built yet. Build it inside the container first:"
    echo "  sudo ./start-auv.sh"
    echo "  cd /ws && colcon build && source install/setup.bash"
    exit 1
fi

# Ready-made profiles from the repo; a profile you saved under the same name in the UI is kept
mkdir -p "$SCRIPT_DIR/mission_data/profiles"
for profile in "$SCRIPT_DIR"/profiles/*.json; do
    [ -e "$profile" ] && cp -n "$profile" "$SCRIPT_DIR/mission_data/profiles/"
done

if docker exec "$CONTAINER_NAME" pgrep -f "$PATTERN" >/dev/null 2>&1; then
    echo "Mission control is already running."
else
    docker exec -d "$CONTAINER_NAME" bash -c \
        "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && \
         exec ros2 run auv_mission_control mission_control --port $PORT >> /ws/mission_data/server.log 2>&1"
    sleep 3
fi

tail -n 5 "$SCRIPT_DIR/mission_data/server.log" 2>/dev/null || true
echo
echo "Open one of these in the laptop's browser:"
for ip in $(hostname -I); do
    echo "  http://$ip:$PORT"
done
