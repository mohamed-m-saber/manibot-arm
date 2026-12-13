#!/bin/bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/config.sh"

if ! $DOCKER info >/dev/null 2>&1; then
  echo "Error: can't talk to the Docker daemon as $(whoami)." >&2
  echo "Add yourself to the docker group and re-login: sudo usermod -aG docker \$USER" >&2
  exit 1
fi

REMOTE_TAG="${IMAGE_NAME}:${IMAGE_TAG}"

if ! $DOCKER image inspect "$REMOTE_TAG" >/dev/null 2>&1; then
  echo "Error: $REMOTE_TAG not found locally. Run ./build.sh first." >&2
  exit 1
fi

echo "Logging in to Docker Hub..."
$DOCKER login

echo "Pushing $REMOTE_TAG..."
$DOCKER push "$REMOTE_TAG"

echo "Done. Pull it elsewhere with:"
echo "  docker pull $REMOTE_TAG"
