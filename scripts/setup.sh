#!/usr/bin/env bash
# SUNGUR-D: USV ROS 2 Humble & Competition RF Compliance Setup Script (Ubuntu 22.04 / Jetson)
set -euo pipefail

COMPETITION_MODE="${1:-}"

echo "=== [SUNGUR-D] Initializing Ubuntu 22.04 / ROS 2 Humble Environment ==="

sudo apt-get update
sudo apt-get install -y software-properties-common curl gnupg lsb-release python3-pip

# Add official ROS 2 Humble apt repository if missing
if [ ! -f /etc/apt/sources.list.d/ros2.list ]; then
    sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        -o /usr/share/keyrings/ros-archive-keyring.gpg
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" \
        | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null
    sudo apt-get update
fi

# Use lightweight ros-base for Jetson Orin Nano (no unnecessary desktop GUI overhead)
sudo apt-get install -y \
    ros-humble-ros-base \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-argcomplete

# Install Python dependencies
pip3 install --user -r requirements.txt

# Persist ROS 2 setup & localhost-only DDS isolation in ~/.bashrc
if ! grep -q "source /opt/ros/humble/setup.bash" "$HOME/.bashrc"; then
    echo "source /opt/ros/humble/setup.bash" >> "$HOME/.bashrc"
fi
if ! grep -q "ROS_LOCALHOST_ONLY=1" "$HOME/.bashrc"; then
    echo "export ROS_LOCALHOST_ONLY=1" >> "$HOME/.bashrc"
fi

# Initialize rosdep safely
if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then
    sudo rosdep init
fi
rosdep update

# TEKNOFEST 2026 §4.1 RF Compliance: Disable built-in 2.4/5.8 GHz Wi-Fi & Bluetooth
if [ "$COMPETITION_MODE" = "--competition-mode" ]; then
    echo "=== [SUNGUR-D] Enforcing TEKNOFEST RF Compliance (Disabling Wi-Fi & BT) ==="
    if command -v nmcli >/dev/null 2>&1; then
        sudo nmcli radio wifi off || true
    fi
    if command -v rfkill >/dev/null 2>&1; then
        sudo rfkill block all || true
    fi
    echo "Wi-Fi & Bluetooth disabled. Verify with: rfkill list"
fi

echo "=== [SUNGUR-D] Setup Complete ==="
