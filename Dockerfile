FROM ros:jazzy-ros-base

# Avoid apt/tzdata etc. blocking the build on interactive prompts.
ENV DEBIAN_FRONTEND=noninteractive

# =============================================================================
# LAYER 1: Neutralize service/init hooks during package installs
# Moved to the very first RUN (before ANY apt-get install, including the ROS
# desktop metapackage below) so it protects every subsequent install from
# systemd/init scripts trying to start services at build time — previously
# this ran AFTER the ros-jazzy-desktop-full install, leaving that one layer
# unprotected.
# =============================================================================
RUN echo '#!/bin/sh\nexit 0' > /usr/sbin/policy-rc.d && \
    chmod +x /usr/sbin/policy-rc.d && \
    ln -sf /bin/true /usr/bin/systemctl

# =============================================================================
# LAYER 2: Base ROS 2 desktop install
# Kept in its own layer, separate from everything else: it's by far the
# largest and least-frequently-changing dependency, so isolating it means
# tweaking any other package list below never invalidates this cache layer.
# =============================================================================
RUN apt-get update && \
    apt-get install -y --no-install-recommends ros-jazzy-desktop-full && \
    rm -rf /var/lib/apt/lists/*

# =============================================================================
# LAYER 3: Extra system packages + system-wide Python packages
# Combines what were previously three separate apt-get layers (editor/tmux/
# DDS/libzbar, python3-serial/pip/portaudio, alsa/pulseaudio/v4l) into one,
# since these are all comparatively small "extra dependency" installs that
# change together far more often than they change independently of each
# other. The pip3 install is chained into the same RUN (rather than its own
# layer) since it depends on python3-pip installed earlier in this same
# command and needs no separate apt-get update.
#
# nano (editor), tmux (terminal multiplexer), Cyclone DDS (ROS middleware),
# libzbar0 (C library required by the pyzbar Python package), portaudio19-dev
# and the alsa/pulseaudio/v4l packages (mic/speaker/camera access). ROS 2
# nodes run via system python3 (not the venv created later), so the pip3
# packages below must be installed system-wide, not just in the venv.
# --break-system-packages is required on Ubuntu 24.04's externally-managed
# Python; --no-cache-dir keeps pip's download cache out of the image.
# =============================================================================
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        nano \
        tmux \
        ros-jazzy-rmw-cyclonedds-cpp \
        libzbar0 \
        python3-serial \
        python3-pip \
        portaudio19-dev \
        alsa-utils \
        pulseaudio-utils \
        libpulse0 \
        v4l-utils && \
    rm -rf /var/lib/apt/lists/* && \
    pip3 install --break-system-packages --ignore-installed --no-cache-dir \
        --default-timeout=120 --retries 5 \
        "numpy<2" pyzbar "mediapipe==0.10.18" ai-edge-litert openai SpeechRecognition pyaudio edge-tts

# =============================================================================
# LAYER 4: Create the non-root "armbot" user
# Renames the image's default "ubuntu" user/group to "armbot" and migrates its
# home directory, rather than creating a brand-new user from scratch.
# =============================================================================
ARG USERNAME=armbot
ARG USER_ID=1000
ARG USER_GID=1000

RUN groupmod --new-name ${USERNAME} ubuntu && \
    usermod --login ${USERNAME} \
        --home /home/${USERNAME} \
        --move-home ubuntu && \
    mkdir -p /home/${USERNAME}/.config && \
    chown -R armbot:armbot /home/${USERNAME}

# =============================================================================
# LAYER 5: Project-specific system-level setup script (runs as root)
# Copied in and executed, then removed in the same RUN so it doesn't linger
# in the final image.
# =============================================================================
COPY armbot.sh /tmp/armbot.sh
RUN chmod +x /tmp/armbot.sh && \
    /tmp/armbot.sh && \
    rm /tmp/armbot.sh

# --- From here on, everything runs as the "armbot" user. ---
# --- Slow, source-independent AI/ML setup happens BEFORE the source copy below, ---
# --- so editing files under armbot/src won't invalidate these layers on rebuild. ---
USER armbot
WORKDIR /home/armbot/armbot_mani_ws

# =============================================================================
# LAYER 6: Python virtual environment + base AI/ML dependencies
# mkdir is folded into this RUN (rather than its own layer) since nothing
# else depends on the empty directory existing on its own; WORKDIR above
# already created it, so this now just guards against older Docker versions
# that don't create WORKDIR with the active USER as owner.
# --system-site-packages lets the venv see the system pip3 packages from
# Layer 3 while keeping these additional/heavier packages isolated to the venv.
# =============================================================================
RUN mkdir -p /home/armbot/armbot_mani_ws && \
    python3 -m venv --system-site-packages /home/armbot/armbot_mani_ws/venv && \
    /home/armbot/armbot_mani_ws/venv/bin/pip install --no-cache-dir --upgrade pip setuptools wheel && \
    /home/armbot/armbot_mani_ws/venv/bin/pip install --no-cache-dir --only-binary=:all: \
        "numpy>=1.26.0" \
        "scipy>=1.12.0" \
        "pandas>=2.2.0" \
        "matplotlib>=3.8.0" \
        "scikit-learn>=1.4.0" \
        "Pillow>=10.3.0" \
        pyzbar \
        openai \
        groq \
        sounddevice \
        noisereduce \
        pyttsx3 \
        pygame \
        pyserial \
        requests \
        pyyaml \
        SpeechRecognition \
        pyaudio \
        edge-tts \
        soundfile

# =============================================================================
# LAYER 7: CPU-only PyTorch stack
# Kept as its own layer deliberately: it's a large, independently-versioned
# download (Python 3.12 wheels, CPU-only index) that rarely changes at the
# same time as the base AI/ML packages above, so splitting it out preserves
# cache reuse for both halves individually.
# =============================================================================
RUN /home/armbot/armbot_mani_ws/venv/bin/pip install --no-cache-dir \
        torch==2.2.2 torchvision==0.17.2 torchaudio==2.2.2 \
        --index-url https://download.pytorch.org/whl/cpu

# --- Everything above this line only rebuilds if apt packages, the venv ---
# --- package list, or armbot.sh change. Source code changes below don't ---
# --- invalidate the (slow) layers above. ---
USER root

# =============================================================================
# LAYER 8: Copy in the ROS 2 workspace source
# First layer that depends on the actual project source, so it's placed as
# late as possible to maximize cache reuse on rebuilds. --chown sets correct
# ownership at copy time, so no separate chown layer is needed for this path.
# =============================================================================
COPY --chown=armbot:armbot armbot_mani_ws/src /home/armbot/armbot_mani_ws/src

# NOTE (removed): the previous version ran a second, broad
# `chown -R armbot:armbot /home/armbot/armbot_mani_ws` here. That's redundant and
# expensive — the venv/torch install above is already correctly owned by
# armbot (it was created under `USER armbot`), and `COPY --chown` already
# covers src/, so a recursive chown over the whole tree only adds a large,
# unnecessary metadata-rewrite across every file in the venv on every build.

# =============================================================================
# LAYER 9: Install workspace ROS 2 dependencies via rosdep (as root)
# Run as root to avoid needing sudo inside the container — rosdep's apt calls
# use "sudo -H apt-get", which fails for a non-root, passwordless user.
# --skip-keys excludes dependencies that aren't resolvable as apt packages
# on this distro.
#
# NOTE: an unresolved key "robotic_arm_moveit_config" also appeared in earlier
# build logs — that looks like a package.xml name mismatch (the actual package
# is named robox_moveit_config), worth checking in the workspace source.
# =============================================================================
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && \
    rosdep update && \
    rosdep install --from-paths /home/${USERNAME}/armbot_mani_ws/src \
        --ignore-src -r -y \
        --skip-keys='warehouse_ros_mongo moveit_py robotic_arm_moveit_config'"

# Drop back to the non-root user for the remaining build/runtime steps.
# WORKDIR is unchanged from Layer 6, so it isn't repeated here.
USER armbot

# =============================================================================
# LAYER 10: Build the ROS 2 workspace
# The main layer that re-runs whenever source under armbot_mani_ws/src changes.
# =============================================================================
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && colcon build"

# =============================================================================
# LAYER 11: Optional AI-folder-specific Python requirements
# Kept after the source COPY since it depends on source content
# (checks both possible locations for a requirements.txt).
# =============================================================================
RUN if [ -f "src/AI/requirements.txt" ]; then \
        /home/armbot/armbot_mani_ws/venv/bin/pip install --no-cache-dir -r src/AI/requirements.txt; \
    elif [ -f "AI/requirements.txt" ]; then \
        /home/armbot/armbot_mani_ws/venv/bin/pip install --no-cache-dir -r AI/requirements.txt; \
    fi

# =============================================================================
# LAYER 12: Shell environment setup
# Auto-source ROS 2 and the workspace overlay, set the DDS middleware and
# domain ID, and enable colcon tab-completion for interactive shells.
# =============================================================================
RUN echo "source /opt/ros/jazzy/setup.bash" >> /home/armbot/.bashrc && \
    echo "source /home/armbot/armbot_mani_ws/install/setup.bash" >> /home/armbot/.bashrc && \
    echo "export ROS_DOMAIN_ID=0" >> /home/armbot/.bashrc && \
    echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /home/armbot/.bashrc && \
    echo "export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp" >> /home/armbot/.bashrc

# =============================================================================
# LAYER 13: Entrypoint
# Copied last since it's the file most likely to be tweaked during
# development, and --chmod sets it executable directly (avoids a separate
# RUN chmod, which would otherwise need USER root since COPY defaults to
# root:root ownership).
# =============================================================================
COPY --chmod=0755 entrypoint.sh /usr/local/bin/entrypoint.sh

# entrypoint.sh starts the GUI app in a detached tmux session, then execs
# CMD (below) as the container's actual foreground process — so the
# container's lifecycle is independent of whether the app is running/attached.
ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["tail", "-f", "/dev/null"]
