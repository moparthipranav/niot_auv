#!/bin/bash
set -e

# --detach: start the container in the background (used by start-mission-ui.sh)
DETACH=0
if [ "$1" = "--detach" ]; then
    DETACH=1
    shift
fi
IMAGE="${1:-auv_software:jazzy}"
CONTAINER_NAME="auv_ros2"
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")" && pwd)"

# Allow local Docker X11 display (safe to ignore if running headless over SSH)
xhost +local:docker >/dev/null 2>&1 || true

# Attach if already running; otherwise start fresh
if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    if [ "$DETACH" = 1 ]; then
        exit 0
    fi
    echo "Attaching to running container '$CONTAINER_NAME'..."
    exec docker exec -it "$CONTAINER_NAME" bash
fi

EXTRA_MOUNTS=()
if [ -d "$SCRIPT_DIR/models" ]; then
    EXTRA_MOUNTS+=(-v "$SCRIPT_DIR/models:/models:ro")
fi

# Keep the build on the host so it survives the container being deleted. Separate from the
# repo's own build/ and install/, which hold paths from builds made outside the container.
BUILD_DIR="$SCRIPT_DIR/.container_build"
mkdir -p "$BUILD_DIR"/{build,install,log}
# Mission runs and UI profiles, kept on the host
DATA_DIR="$SCRIPT_DIR/mission_data"
mkdir -p "$DATA_DIR"
if [ ! -f "$BUILD_DIR/install/setup.bash" ]; then
    echo "No saved build found: copying the one in the image (rebuild to pick up new code)..."
    docker run --rm --entrypoint bash -v "$BUILD_DIR:/saved" "$IMAGE" -c \
        'for d in build install; do if [ -d "/ws/$d" ]; then cp -a "/ws/$d/." "/saved/$d/"; fi; done'
fi

RUN_MODE=(-it)
if [ "$DETACH" = 1 ]; then
    RUN_MODE=(-dit)  # a tty keeps bash, and so the container, running in the background
fi

echo "Starting '$CONTAINER_NAME' from image '$IMAGE' (live-linked to $SCRIPT_DIR/src)..."
exec docker run "${RUN_MODE[@]}" --rm \
    --name "$CONTAINER_NAME" \
    --network=host \
    --privileged \
    -v "$SCRIPT_DIR/src:/ws/src" \
    -v "$BUILD_DIR/build:/ws/build" \
    -v "$BUILD_DIR/install:/ws/install" \
    -v "$BUILD_DIR/log:/ws/log" \
    -v "$DATA_DIR:/ws/mission_data" \
    "${EXTRA_MOUNTS[@]}" \
    -v /dev:/dev \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -e DISPLAY="${DISPLAY:-:0}" \
    -e QT_X11_NO_MITSHM=1 \
    -e ROS_DOMAIN_ID=42 \
    "$IMAGE"
