#!/bin/bash
# =============================================================================
# Booster K1 RoboCup Soccer - Environment Setup
# =============================================================================
# Run this script on the Jetson Orin NX (K1 Edu) to set up the development
# environment.
#
# Usage:
#   chmod +x setup.sh
#   ./setup.sh
# =============================================================================
set -e

echo "=============================================="
echo " Booster K1 Soccer - Environment Setup"
echo "=============================================="

# ── System dependencies ─────────────────────────────────────────
echo ""
echo "[1/6] Installing system dependencies..."
sudo apt-get update -qq
sudo apt-get install -y --no-install-recommends \
    python3-pip \
    python3-dev \
    python3-numpy \
    python3-opencv \
    python3-yaml \
    cmake \
    build-essential \
    git \
    curl \
    net-tools \
    htop \
    vim

# ── ROS2 Humble (if not already installed) ─────────────────────
echo ""
echo "[2/6] Checking ROS2 Humble..."
if [ -f /opt/ros/humble/setup.bash ]; then
    echo "  ROS2 Humble already installed."
else
    echo "  Installing ROS2 Humble..."
    sudo apt-get install -y software-properties-common
    sudo add-apt-repository -y universe
    sudo apt-get update -qq
    sudo apt-get install -y ros-humble-ros-base
    echo "  ROS2 Humble installed."
fi

# Source ROS2
source /opt/ros/humble/setup.bash 2>/dev/null || true

# ── Python packages ────────────────────────────────────────────
echo ""
echo "[3/6] Installing Python packages..."
pip3 install --upgrade pip
pip3 install \
    ultralytics \
    onnxruntime-gpu \
    opencv-python \
    pyyaml \
    numpy \
    pytest

# ── TensorRT (Jetson-specific) ─────────────────────────────────
echo ""
echo "[4/6] Setting up TensorRT..."
if [ -f /usr/src/tensorrt/bin/trtexec ]; then
    echo "  TensorRT already installed."
else
    echo "  Installing TensorRT..."
    sudo apt-get install -y tensorrt nvidia-tensorrt
    echo "  TensorRT installed."
fi

# ── Create colcon workspace ─────────────────────────────────────
echo ""
echo "[5/6] Setting up workspace..."
WORKSPACE_DIR=$(dirname "$(dirname "$(realpath "$0")")")
cd "$WORKSPACE_DIR"

# Install ROS2 build tools
sudo apt-get install -y python3-colcon-common-extensions python3-rosdep

# Initialize rosdep
sudo rosdep init 2>/dev/null || true
rosdep update

# ── Model files ─────────────────────────────────────────────────
echo ""
echo "[6/6] Model files..."
MODEL_DIR="$WORKSPACE_DIR/models"
mkdir -p "$MODEL_DIR"

echo ""
echo "=============================================="
echo " Setup complete!"
echo ""
echo " Next steps:"
echo "  1. Place YOLO model files in: $MODEL_DIR"
echo "     - ball_v8n.pt / ball_v8n.engine"
echo "     - goal_v8n.pt / goal_v8n.engine"
echo "     - robot_v8n.pt / robot_v8n.engine"
echo ""
echo "  2. Build the workspace:"
echo "     source /opt/ros/humble/setup.bash"
echo "     ./scripts/build.sh"
echo ""
echo "  3. Run the system:"
echo "     source install/setup.bash"
echo "     ros2 launch launch/soccer_bringup.launch.py"
echo "=============================================="
