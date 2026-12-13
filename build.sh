#!/bin/bash
set -euo pipefail  # stop on error, undefined vars, or a failed step in a pipe

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/config.sh"

# Fail fast with a clear message instead of a raw "permission denied" from
# the docker CLI if the current user isn't in the `docker` group yet.
if ! $DOCKER info >/dev/null 2>&1; then
  echo "Error: can't talk to the Docker daemon as $(whoami)." >&2
  echo "Add yourself to the docker group and re-login: sudo usermod -aG docker \$USER" >&2
  exit 1
fi

# Build context: this script assumes it lives next to the Dockerfile,
# armbot.sh, and the armbot/ workspace folder. Override by passing a path
# as the first argument, e.g. ./build.sh /path/to/project --no-cache
BUILD_CONTEXT="$SCRIPT_DIR"
if [ $# -gt 0 ] && [ "${1:0:1}" != "-" ]; then
  BUILD_CONTEXT="$1"
  shift
fi

if [ ! -f "$BUILD_CONTEXT/Dockerfile" ]; then
  echo "Error: no Dockerfile found in $BUILD_CONTEXT" >&2
  exit 1
fi

# Match the in-container "armbot" user's UID/GID to the host user running
# this script. Without this, files the container creates (build artifacts,
# anything under a future bind mount) can end up owned by a UID that doesn't
# match your host user, and device/X11/pulse permissions can get messy.
USER_ID="$(id -u)"
USER_GID="$(id -g)"

echo "Building ${IMAGE_NAME}:${IMAGE_TAG} from ${BUILD_CONTEXT} (USER_ID=${USER_ID}, USER_GID=${USER_GID})..."

$DOCKER build \
  --build-arg USERNAME=armbot \
  --build-arg USER_ID="${USER_ID}" \
  --build-arg USER_GID="${USER_GID}" \
  -t "${IMAGE_NAME}:${IMAGE_TAG}" \
  "$@" \
  "$BUILD_CONTEXT"

echo "Built ${IMAGE_NAME}:${IMAGE_TAG}"
