#!/bin/bash
# Shared configuration for build.sh and run.sh.
# Keeping these in one place means the two scripts can never reference
# different image/container names by accident.

IMAGE_NAME="robox4industries/robox_armbot"
IMAGE_TAG="latest"
CONTAINER_NAME="armbot_mani_container"

# Requires your user to be in the `docker` group:
#   sudo usermod -aG docker $USER   (then log out/in or reboot)
# Set back to "sudo docker" here if you'd rather not do that.
DOCKER="docker"
