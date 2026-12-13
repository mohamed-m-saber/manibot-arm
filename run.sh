#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/config.sh"

# Check Docker
if ! $DOCKER info >/dev/null 2>&1; then
    echo "Error: can't talk to Docker daemon as $(whoami)." >&2
    exit 1
fi

# Check image
if ! $DOCKER image inspect "${IMAGE_NAME}:${IMAGE_TAG}" >/dev/null 2>&1; then
    echo "Error: image ${IMAGE_NAME}:${IMAGE_TAG} not found." >&2
    exit 1
fi

# Remove existing container
$DOCKER rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true

# Robot configuration
CONFIG_DIR="${CONFIG_DIR:-$SCRIPT_DIR/robot-config}"

if [ ! -d "$CONFIG_DIR" ]; then
    mkdir -p "$CONFIG_DIR"
fi

# Detect hardware devices
shopt -s nullglob
DEVICE_FLAGS=()

for dev in /dev/ttyUSB* /dev/ttyACM* /dev/ttyAMA* /dev/video* /dev/ttyTHS*; do
    if [ -c "$dev" ]; then
        DEVICE_FLAGS+=(--device="$dev")
    fi
done

shopt -u nullglob

# Groups needed for robot hardware
GROUP_FLAGS=(
    --group-add dialout
    --group-add video
)

# Start container
$DOCKER run -dit \
    --name "$CONTAINER_NAME" \
    --network host \
    --restart unless-stopped \
    -v "$CONFIG_DIR":/home/armbot/armbot/robot-config:ro \
    "${DEVICE_FLAGS[@]}" \
    "${GROUP_FLAGS[@]}" \
    "${IMAGE_NAME}:${IMAGE_TAG}" \
    tail -f /dev/null

echo "Started $CONTAINER_NAME"
