#!/bin/bash
# =============================================================================
# Booster K1 RoboCup Soccer - Build Script
# =============================================================================
# Builds all ROS2 packages using colcon.
#
# Usage:
#   chmod +x build.sh
#   ./build.sh              # Debug build
#   ./build.sh --release     # Release/optimized build
# =============================================================================
set -e

echo "=============================================="
echo " Booster K1 Soccer - Build"
echo "=============================================="

# Source ROS2
if [ -f /opt/ros/humble/setup.bash ]; then
    source /opt/ros/humble/setup.bash
else
    echo "ERROR: ROS2 Humble not found at /opt/ros/humble/"
    echo "Run scripts/setup.sh first."
    exit 1
fi

# Determine workspace directory
WORKSPACE_DIR=$(dirname "$(dirname "$(realpath "$0")")")
cd "$WORKSPACE_DIR"

BUILD_TYPE="RelWithDebInfo"
if [ "$1" = "--release" ]; then
    BUILD_TYPE="Release"
    echo "Build type: Release (optimized)"
else
    echo "Build type: RelWithDebInfo (debug symbols)"
fi

# Install dependencies
echo ""
echo "[1/3] Installing package dependencies..."
rosdep install --from-paths src --ignore-src -r -y 2>/dev/null || \
    echo "  (Some system deps may already be installed)"

# Build
echo ""
echo "[2/3] Building packages..."
colcon build \
    --symlink-install \
    --cmake-args \
        -DCMAKE_BUILD_TYPE=$BUILD_TYPE \
        -DCMAKE_CXX_FLAGS="-Wall -Wextra" \
    --event-handlers console_direct+

# Source the workspace
echo ""
echo "[3/3] Sourcing workspace..."
source install/setup.bash 2>/dev/null || true

echo ""
echo "=============================================="
echo " Build complete!"
echo ""
echo " To use the workspace in new terminals:"
echo "   source $(pwd)/install/setup.bash"
echo "=============================================="

# Optional: run tests
if [ "$2" = "--test" ]; then
    echo ""
    echo "Running tests..."
    colcon test --event-handlers console_direct+
    colcon test-result --verbose
fi
