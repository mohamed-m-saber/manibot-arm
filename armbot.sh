#!/bin/bash
set -e
export DEBIAN_FRONTEND=noninteractive

echo "=========================================="
echo "  armbot COMPLETE SETUP (Docker build)"
echo "  ROS2 Jazzy + AI Packages + Dependencies"
echo "=========================================="
echo ""

# Defensive: the base image (osrf/ros:jazzy-desktop-full) already ships a
# working ROS2 apt source + keyring. If any duplicate/conflicting ros2.list
# exists (e.g. from a previous script run), remove it so apt doesn't choke
# on "Conflicting values set for option Signed-By".

# Color codes
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
RED='\033[0;31m'
NC='\033[0m' # No Color

# ==========================================
# 1. SYSTEM UPDATE
# ==========================================
echo -e "${GREEN}[1/11] Updating system...${NC}"
apt update && apt upgrade -y

# ==========================================
# 2. SSH CLIENT/SERVER PACKAGES (no service start — not usable at build time)
# ==========================================
echo -e "${GREEN}[2/11] Installing SSH packages...${NC}"
apt install -y openssh-server openssh-client || true
dpkg --configure -a || true
# NOTE: systemctl enable/start/status removed — no systemd/PID1 in a build container.
# If you need SSH running INSIDE a container at runtime, start it manually via
# `docker run ... service ssh start` or an ENTRYPOINT script, not here.

# ==========================================
# 3. ESSENTIAL TOOLS
# ==========================================
echo -e "${GREEN}[3/11] Installing essential build tools...${NC}"
apt install -y \
    software-properties-common \
    curl \
    gnupg \
    lsb-release \
    build-essential \
    cmake \
    git \
    wget \
    net-tools

# ==========================================
# 4. PYTHON DEVELOPMENT PACKAGES
# (ROS2 Jazzy itself is already installed via the osrf/ros:jazzy-desktop-full base image —
#  no need to re-add the apt repo or reinstall ros-jazzy-desktop here)
# ==========================================
echo -e "${GREEN}[4/11] Installing Python development packages...${NC}"
apt install -y \
    python3-pip \
    python3-dev \
    python3-venv \
    python3-setuptools \
    python3-wheel \
    python3-yaml \
    python3-numpy \
    python3-scipy \
    python3-matplotlib \
    python3-colcon-common-extensions \
    python3-rosdep

# ==========================================
# 5. SYSTEM-LEVEL OPENCV (for cv_bridge)
# ==========================================
echo -e "${GREEN}[5/11] Installing system OpenCV...${NC}"
apt install -y \
    python3-opencv \
    libopencv-dev

# ==========================================
# 6. AI/ML PACKAGE DEPENDENCIES
# ==========================================
echo -e "${GREEN}[6/11] Installing AI package dependencies...${NC}"
apt install -y \
    libzbar0 \
    libzbar-dev \
    libatlas-base-dev \
    libopenblas-dev \
    libjpeg-dev \
    zlib1g-dev \
    portaudio19-dev \
    python3-pyaudio \
    espeak \
    libespeak-dev \
    mpg123 \
    ffmpeg \
    flac \
    libflac-dev

# ==========================================
# 7. ROS2 PACKAGES
# ==========================================
echo -e "${GREEN}[7/11] Installing ROS2 packages...${NC}"
apt install -y \
    ros-jazzy-moveit \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-controller-manager \
    ros-jazzy-xacro \
    ros-jazzy-joint-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joy \
    ros-jazzy-teleop-twist-joy \
    ros-jazzy-cv-bridge \
    ros-jazzy-vision-opencv \
    ros-jazzy-tf2-tools \
    ros-jazzy-tf2-geometry-msgs \
    ros-jazzy-rviz2 \
    ros-jazzy-image-transport

# ==========================================
# 8. CONTROLLER SUPPORT
# ==========================================
echo -e "${GREEN}[8/11] Installing controller support...${NC}"
apt install -y \
    joystick \
    jstest-gtk

# ==========================================
# 9. INITIALIZE ROSDEP
# ==========================================
echo -e "${GREEN}[9/11] Initializing rosdep...${NC}"
rosdep init || true
rosdep update

# ==========================================
# 10. CLEAN UP APT CACHE
# ==========================================
echo -e "${GREEN}[10/11] Cleaning apt cache...${NC}"
rm -rf /var/lib/apt/lists/*

echo ""
echo -e "${GREEN}=========================================="
echo "  System packages installed."
echo "  (Python venv / pip AI packages, workspace"
echo "   rosdep install, and colcon build happen"
echo "   as the armbot user later in the Dockerfile.)"
echo -e "==========================================${NC}"
